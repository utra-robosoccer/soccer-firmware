"""run_policy.reset_slaves against a scripted slave (no hardware).

A real MasterLink reads synthetic tele_master_t frames from a fake serial port
(test_link.FakeSerial). The fake plays the master and one slave in virtual time
(run_policy.time is patched): the master re-sends the last host command every
2 ms exchange, and the slave mirrors the SLAVE_REQ_RESET handling in
firmware/slave/slave_general/Core/Src/main.c. It stages a RESETTING frame,
blocks for the round with that frame frozen, stages a post-round frame, and
drops to READY on the first non-RESET command after the round.

Two orderings. Motors clean before the reset: the stale RESETTING frame already
looks clean. The old wait broke on it, dropped the request mid-round and gave up
while the slave was still RESETTING. Motors in FAULT before the reset: the stale
frame looks dirty, so the old wait happened to be right (the bench-verified case).
"""
import os
import sys
import tempfile
import time
import unittest
from unittest import mock

HERE = os.path.dirname(os.path.abspath(__file__))
ROOT = os.path.abspath(os.path.join(HERE, "..", ".."))
sys.path.insert(0, os.path.join(ROOT, "host", "apps"))   # run_policy is a script, not a pkg

import master_link.protocol as P    # noqa: E402
from test_link import FakeSerial    # noqa: E402

EXCHANGE_US = 2000      # one master cycle at 500 Hz
ROUND_US = 930_000      # one blocking reset round, nominal (clear + sweep + verify)
N_MOTORS = 2


class _MasterSlaveSim(FakeSerial):
    """Fake serial port for the master and one slave, stepped one SPI exchange at a time."""

    def __init__(self, fault_before):
        super().__init__()
        self.t_us = 0
        self.req = P.SLAVE_REQ_NONE    # slave req in the last host command (re-sent every cycle)
        self.req_log = []              # (t_us, req) per host command
        self.round_ends = []           # t_us at which each round ended
        self.state = P.SLAVE_READY
        self.dirty = fault_before
        self.round_end_us = None       # set while the slave blocks in a round
        self._stage()

    def _stage(self):
        # time_slave_us = the exchange this frame answers; the motors as they are now
        self.frame = (self.t_us, self.state, self.dirty)

    def write(self, data):
        mt, _seq, pl, _n = P.decode_frame(bytearray(data))
        assert mt == P.USB_MSG_CMD
        self.req = P.parse_cmd_master(pl).slaves[0].req
        self.req_log.append((self.t_us, self.req))
        return super().write(data)

    def exchange(self):
        self.t_us += EXCHANGE_US
        if self.round_end_us is not None:
            if self.t_us < self.round_end_us:
                return                  # blocked: nothing staged, the frame stays frozen
            self.round_end_us = None
            self.round_ends.append(self.t_us)
            self.dirty = False          # the round cleared the fault
            self._stage()               # post-round frame, still RESETTING
            return
        if self.req == P.SLAVE_REQ_RESET:
            if self.state != P.SLAVE_RESETTING:
                self.state = P.SLAVE_RESETTING
                self._stage()           # pre-round frame: the motors as they were
                self.round_end_us = self.t_us + ROUND_US
                return
        elif self.state == P.SLAVE_RESETTING:
            self.state = P.SLAVE_READY  # resetting_drop(), boot checks passed
        self._stage()                   # normal per-exchange restage

    def tele_frame(self, cycle_id):
        stamp, state, dirty = self.frame
        tm = P.TeleMaster()
        tm.cycle_id = cycle_id & 0xFFFF
        tm.time_master_us = self.t_us & 0xFFFFFFFF
        tm.n_slaves = 1
        tm.status.spi[0].alive = 1
        sl = tm.slaves[0]
        sl.state = state
        sl.n_motors = N_MOTORS
        sl.time_slave_us = stamp & 0xFFFFFFFF
        for i in range(N_MOTORS):
            mo = sl.motors[i]
            if dirty:
                mo.state = P.MOTOR_FAULT
                mo.fault = P.MOTOR_FAULT_RS_REPORTED
                mo.rs.fault_bits = P.RS_FAULT_OVERTEMP
            else:
                mo.state = P.MOTOR_DISABLED
        return P.encode_frame(P.USB_MSG_TELE, P.pack_tele_master(tm))


class _VirtualTime:
    """Stands in for run_policy's `time` module. sleep() runs the sim forward in
    virtual time, then delivers one telemetry frame and waits (in real time) until
    the link has ingested it, so latest_state() reflects the new virtual time."""

    def __init__(self, sim, link):
        self.sim, self.link = sim, link
        self.cycle = 0

    def monotonic(self):
        return self.sim.t_us / 1e6

    def sleep(self, s):
        end = self.sim.t_us + round(s * 1e6)
        while self.sim.t_us < end:
            self.sim.exchange()
        n = self.link.robot_frame_no()
        self.cycle += 1
        self.sim.feed(self.sim.tele_frame(self.cycle))
        deadline = time.monotonic() + 2.0
        while self.link.robot_frame_no() == n:
            if time.monotonic() > deadline:
                raise AssertionError("telemetry frame never ingested")
            time.sleep(0.001)


class ResetSlavesWait(unittest.TestCase):
    def _reset(self, fault_before):
        import run_policy
        from master_link import link as linkmod
        sim = _MasterSlaveSim(fault_before)
        with tempfile.TemporaryDirectory() as d:
            with mock.patch.object(linkmod.serial, "Serial", return_value=sim):
                lk = linkmod.MasterLink(port="fakeport", policy_name="test",
                                        log_dir=os.path.join(d, "logs"))
            try:
                with mock.patch.object(run_policy, "time", _VirtualTime(sim, lk)):
                    ok, states = run_policy.reset_slaves(lk, {0})
            finally:
                lk.close()
        return sim, ok, states

    def _check(self, fault_before):
        sim, ok, states = self._reset(fault_before)
        self.assertTrue(ok)
        self.assertEqual(states, {0: "READY"})
        self.assertEqual(len(sim.round_ends), 1)             # one round, no re-run
        # The request was held until the round had ended, not dropped on the
        # RESETTING frame staged before it.
        first_drop = next(t for t, req in sim.req_log if req != P.SLAVE_REQ_RESET)
        self.assertGreaterEqual(first_drop, sim.round_ends[0])

    def test_clean_before_reset(self):
        self._check(fault_before=False)

    def test_fault_before_reset(self):
        self._check(fault_before=True)


if __name__ == "__main__":
    unittest.main()
