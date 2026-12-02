#!/usr/bin/env python3
"""Scenario tests: the real firmware against emulated RobStride motors, judged only through the host
link (what the Jetson would see) and the motors' own ground truth.

    python3 test_sim.py [--setup S ...]      default: every setup with ELFs under build/

Each setup runs one sequence: boot (id sweep, zero_sta and firmware-version checks) -> arm every
motor -> track a small step -> a motor-reported fault and an unplugged motor, recovered with the
slave reset -> host goes silent -> garbage on the host link -> the boot checks catching a missing
motor, a wrong zero_sta and a wrong firmware version on a reset round. Behaviour only: virtual time,
never timing evidence (ADR-007). Takes a few minutes of wall time per setup.
"""
import argparse
import os
import sys

HERE = os.path.dirname(os.path.abspath(__file__))
sys.path.insert(0, HERE)
import robosim  # noqa: E402
from jetson import Host  # noqa: E402


class Checker:
    def __init__(self, setup):
        self.setup, self.failures = setup, []

    def check(self, name, ok, detail=""):
        print(f"  {'PASS' if ok else 'FAIL'}  {name}" + (f"  ({detail})" if detail else ""), flush=True)
        if not ok:
            self.failures.append(f"{self.setup}: {name} {detail}")
        return ok


def wait_for(h, cond, ms, step_ms=None):
    """Advance in small steps (default one host period) until cond() holds or `ms` of virtual time
    passed; return cond()."""
    t_end = h.robot.vt_ms + ms
    while h.robot.vt_ms < t_end:
        if cond():
            return True
        h.advance(step_ms or h.host_period_ms)
    return cond()


def run_setup(setup):
    c = Checker(setup)
    print(f"\n== {setup}")
    with robosim.Robot(setup) as robot:
        h = Host(robot)
        P = h.P
        everyone = h.targets()
        allmask = {s.index: (1 << len(s.motors)) - 1 for s in robot.slaves}
        m = lambda t: h.motors()[t]                                      # noqa: E731
        names = lambda: {k: f"{v.state_name}/{v.fault_name}" for k, v in h.motors().items()}  # noqa: E731
        slave_names = lambda: {k: v.state_name for k, v in h.slaves().items()}             # noqa: E731
        truth = lambda t: robot.motor(t[0], h.can_id(t))                 # noqa: E731
        robot_state = lambda: P.ROBOT_STATE_NAMES.get(h.tele().robot_state)                 # noqa: E731

        # 1. boot: the master waits ~3 s; each slave sweeps the bus and verifies every motor
        h.boot()
        sl = h.slaves()
        c.check("boot: every slave answering and READY",
                len(sl) == len(robot.slaves) and all(x.alive and x.state == P.SLAVE_READY for x in sl.values()),
                str(slave_names()))
        c.check("boot: boot_result clean (all found, nothing unexpected, zero_sta and version pass)",
                all(x.found_mask == allmask[i] and x.unexpected_id == 0 and x.zero_sta_fail_mask == 0
                    and x.version_fail_mask == 0 for i, x in sl.items()),
                str({i: (hex(x.found_mask), x.unexpected_id, hex(x.zero_sta_fail_mask), hex(x.version_fail_mask))
                     for i, x in sl.items()}))
        c.check("boot: every motor DISABLED and READY",
                wait_for(h, lambda: len(h.motors()) == len(everyone) and all(
                    v.state == P.MOTOR_DISABLED and v.flags & P.MOTOR_FLAG_READY for v in h.motors().values()), 50),
                str(names()))
        c.check("boot: robot READY", robot_state() == "READY", robot_state())
        wire = robot.wire()
        c.check("boot: no partial SPI exchanges", all(w["partial"] == 0 for w in wire), str(wire))
        c.check("boot: no slave SPI resyncs or command CRC errors",
                all(x.resyncs == 0 and x.cmd_crc_errors == 0 for x in h.slaves().values()),
                str({i: (x.resyncs, x.cmd_crc_errors) for i, x in h.slaves().items()}))

        # 2. arm every motor, holding where it is
        h.hold(P.MOTOR_REQ_ENABLE, everyone)
        armed = wait_for(h, lambda: all(v.state == P.MOTOR_ENABLED and v.rs_mode == P.RS_MODE_RUN
                                        for v in h.motors().values()), 300)
        c.check("arm: every motor ENABLED with rs_mode RUN within 300 ms", armed, str(names()))
        c.check("arm: every emulated motor in Run", all(truth(t)["mode"] == "Run" for t in everyone))
        c.check("arm: robot RUNNING", robot_state() == "RUNNING", robot_state())

        # 3. track a small step (well under the torque trip: kp 15 x 0.02 rad = 0.3 N*m)
        target = {t: v.pos + 0.02 for t, v in h.motors().items()}
        for t, p in target.items():
            h.hold(P.MOTOR_REQ_ENABLE, [t], p)
        h.advance(1000)
        errs = {t: abs(truth(t)["pos"] - p) for t, p in target.items()}
        c.check("track: every shaft within 3 mrad of its target after 1 s", max(errs.values()) < 0.003,
                f"worst {max(errs.values()) * 1000:.2f} mrad; friction deadband Fc/kp = 1.3 mrad")
        gap = max(abs(v.pos - truth(t)["pos"]) for t, v in h.motors().items())
        c.check("track: telemetry position matches the shaft", gap < 0.001, f"{gap * 1000:.2f} mrad")

        # 4. a motor reports a fault, another goes silent on CAN; the rest keep running
        first, last = everyone[0], everyone[-1]
        robot.motor_do(first[0], h.can_id(first), "InjectFault 2")     # overtemperature
        c.check("fault: motor FAULT / RS_REPORTED within 50 ms",
                wait_for(h, lambda: m(first).fault == P.MOTOR_FAULT_RS_REPORTED, 50),
                f"{m(first).state_name}/{m(first).fault_name}")
        c.check("fault: its 0x3022 fault word read back (not 0, not the 0xFFFFFFFF sentinel)",
                wait_for(h, lambda: m(first).rs_fault_word not in (0, 0xFFFFFFFF), 50),
                f"{m(first).rs_fault_word:#010x}")
        robot.motor_do(last[0], h.can_id(last), "Present false")
        c.check("unplug: FAULT / FEEDBACK_TIMEOUT within 150 ms",
                wait_for(h, lambda: m(last).fault == P.MOTOR_FAULT_FEEDBACK_TIMEOUT, 150),
                f"{m(last).state_name}/{m(last).fault_name}")
        c.check("fault: the other motors stay ENABLED",
                all(m(t).state == P.MOTOR_ENABLED for t in everyone if t not in (first, last)), str(names()))
        c.check("fault: robot DEGRADED", robot_state() == "DEGRADED", robot_state())

        # 5. recovery is the slave reset, accepted only once nothing is armed
        robot.motor_do(last[0], h.can_id(last), "Present true")
        h.hold(P.MOTOR_REQ_STOP, everyone)
        c.check("recover: STOP leaves no motor armed within 500 ms",
                wait_for(h, lambda: not any(v.state in (P.MOTOR_ENABLING, P.MOTOR_ENABLED, P.MOTOR_STOPPING)
                                            for v in h.motors().values()), 500), str(names()))
        c.check("recover: slave reset comes back clean", h.reset_slaves(), str(names()))
        c.check("recover: every slave READY, every motor DISABLED and READY",
                all(x.state == P.SLAVE_READY for x in h.slaves().values()) and all(
                    v.state == P.MOTOR_DISABLED and v.fault == P.MOTOR_FAULT_NONE and v.flags & P.MOTOR_FLAG_READY
                    for v in h.motors().values()), f"{slave_names()} {names()}")
        c.check("recover: the emulated fault is cleared", truth(first)["faults"] == 0, str(truth(first)))
        h.hold(P.MOTOR_REQ_ENABLE, everyone)
        c.check("recover: ENABLE re-arms every motor within 300 ms",
                wait_for(h, lambda: all(v.state == P.MOTOR_ENABLED for v in h.motors().values()), 300), str(names()))

        # 6. the host goes silent while armed: the master's host-death watchdog stops everything
        h.release()
        c.check("host death: status.host.lost within 50 ms of silence",
                wait_for(h, lambda: h.tele().status.host.lost == 1, 50))
        h.advance(500)
        c.check("host death: every motor back to DISABLED (controlled stop, no fault) 0.5 s later",
                all(v.state == P.MOTOR_DISABLED and v.fault == P.MOTOR_FAULT_NONE for v in h.motors().values()),
                str(names()))
        c.check("host death: every emulated motor out of Run",
                all(truth(t)["mode"] != "Run" for t in everyone))
        h.hold(P.MOTOR_REQ_STOP, everyone)
        c.check("host death: an all-STOP command from the host clears host.lost",
                wait_for(h, lambda: h.tele().status.host.lost == 0, 50))

        # 7. garbage on the host link, then a valid frame: the scanner must skip exactly the garbage.
        #    (Garbage alone sits in the scanner until 8 header bytes are there to judge.)
        before, cycle0 = h.tele().status.usb.rx_discarded_bytes, h.tele().cycle_id
        robot.send(bytes([0xA5] * 7) + P.encode_frame(P.USB_MSG_PING))
        h.raws.pop(P.USB_MSG_PING, None)
        h.advance(100)
        after = h.tele().status.usb.rx_discarded_bytes
        c.check("junk: master discards exactly the 7 garbage bytes", after - before == 7,
                f"rx_discarded_bytes {before} -> {after}")
        c.check("junk: the PING behind the garbage is still answered", P.USB_MSG_PING in h.raws)
        c.check("junk: telemetry keeps flowing", (h.tele().cycle_id - cycle0) % 65536 >= 45)

        # 8. the boot checks, re-run by a slave reset, catch what a real bus can get wrong
        s0 = everyone[1][0]
        robot.motor_do(s0, h.can_id(everyone[1]), "Present false")
        h.reset_slaves()
        x = h.slaves()[s0]
        c.check("verify: a missing motor -> slave BLOCKED, found_mask without it, motor ABSENT",
                x.state == P.SLAVE_BLOCKED and x.found_mask == allmask[s0] & ~(1 << everyone[1][1])
                and m(everyone[1]).state == P.MOTOR_ABSENT,
                f"{x.state_name} found {x.found_mask:#04x} {m(everyone[1]).state_name}")
        robot.motor_do(s0, h.can_id(everyone[1]), "Present true")
        other = {"RS00": "560002032407", "RS02": "560000032407"}   # the other bench model's bytes
        wrong = next((t for t in reversed(everyone) if h.cfg[t].model in other), None)
        robot.motor_do(first[0], h.can_id(first), "ZeroSta 0")
        if wrong:
            own_fw = truth(wrong)["fw"].replace("-", "")
            robot.motor_do(wrong[0], h.can_id(wrong), f'FirmwareVersion "{other[h.cfg[wrong].model]}"')
        h.reset_slaves()
        x = h.slaves()[first[0]]
        c.check("verify: zero_sta 0 -> slave BLOCKED with that motor in zero_sta_fail_mask",
                x.state == P.SLAVE_BLOCKED and x.zero_sta_fail_mask == 1 << first[1],
                f"{x.state_name} zero_sta_fail {x.zero_sta_fail_mask:#04x}")
        if wrong:
            c.check("verify: another model's firmware bytes -> that motor in version_fail_mask",
                    h.slaves()[wrong[0]].version_fail_mask == 1 << wrong[1],
                    f"version_fail {h.slaves()[wrong[0]].version_fail_mask:#04x}")
        h.hold(P.MOTOR_REQ_ENABLE, everyone)
        h.advance(100)
        c.check("verify: while BLOCKED every ENABLE is rejected (REQ_REJECTED, stays DISABLED)",
                all(v.state == P.MOTOR_DISABLED and v.flags & P.MOTOR_FLAG_REQ_REJECTED for v in h.motors().values()),
                str(names()))
        c.check("verify: robot BLOCKED", robot_state() == "BLOCKED", robot_state())
        robot.motor_do(first[0], h.can_id(first), "ZeroSta 1")
        if wrong:
            robot.motor_do(wrong[0], h.can_id(wrong), f'FirmwareVersion "{own_fw}"')
        c.check("verify: fixed, a reset round brings the slave back to READY",
                h.reset_slaves() and all(x.state == P.SLAVE_READY for x in h.slaves().values()), str(slave_names()))
    return c.failures


def main():
    ap = argparse.ArgumentParser(description="emulator scenario tests")
    ap.add_argument("--setup", action="append", help="setup(s) to test (default: every built setup)")
    a = ap.parse_args()
    setups = a.setup or sorted(d for d in os.listdir(os.path.join(HERE, "build"))
                               if os.path.isfile(os.path.join(HERE, "build", d, "master.elf")))
    if not setups:
        sys.exit("nothing built: python3 robosim.py build --setup <setup>")
    failures = []
    for s in setups:
        failures += run_setup(s)
    print(f"\n{len(failures)} failure(s)" + "".join(f"\n  {f}" for f in failures))
    sys.exit(1 if failures else 0)


if __name__ == "__main__":
    main()
