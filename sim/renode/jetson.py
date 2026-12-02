#!/usr/bin/env python3
"""Be the Jetson by hand: a console on the master's host link, with virtual time frozen between
your commands.

    python3 jetson.py [--setup 1s_5m]        (Linux/WSL; build first: python3 robosim.py build)

Nothing happens in the firmware until you advance time (`boot`, `step`, `run`). Frames you send
land at the current virtual instant, so the same commands always give the same numbers. Framing,
CRCs and the structs are the production ones (host/master_link/protocol.py, the ctypes mirror of
protocol_wire.h); the firmware is the production source built for Renode (see README.md for what
is substituted).

Type `help` for the commands, `help <command>` for details.
"""
import argparse
import cmd
import importlib.util
import os
import struct
import sys
from types import SimpleNamespace

HERE = os.path.dirname(os.path.abspath(__file__))
sys.path.insert(0, HERE)
import robosim  # noqa: E402


def load_protocol():
    """host/master_link/protocol.py on its own: importing the master_link package would regenerate
    motor_config_gen.py into the tree if it is missing, and the sim needs nothing from it."""
    path = os.path.join(robosim.REPO, "host", "master_link", "protocol.py")
    spec = importlib.util.spec_from_file_location("master_link_protocol", path)
    mod = importlib.util.module_from_spec(spec)
    spec.loader.exec_module(mod)
    return mod


class Host:
    """The Jetson's side of the protocol with no console: sends one cmd_master_t per host period
    while time advances, and decodes what the master sends back. Used by the console below and by
    test_sim.py. Commands are level-triggered, as on the real host: what you hold is re-sent every
    host period until you change it or release()."""

    def __init__(self, robot: robosim.Robot):
        self.P = load_protocol()
        self.robot = robot
        rates = robosim.rates()
        self.cycle_ms = 1000.0 / rates["MASTER_POLL_HZ"]
        self.host_period_ms = 1000.0 / rates["HOST_CMD_HZ"]
        self.cfg = {(s.index, m.idx): m for s in robot.slaves for m in s.motors}
        self.buf = bytearray()
        self.last = {}             # msg type -> payload of the newest frame
        self.raws = {}             # msg type -> raw bytes (header + payload) of the newest frame
        self.held = {}             # (slave, motor index) -> cmd motor dict the "host loop" keeps sending
        self.reset = set()         # slave indices whose SLAVE_REQ_RESET is asserted
        self.talking = False       # the host loop is running (sending every host period)
        self.cmd_seq = 0
        self.last_send_ms = -1e9

    # ── time and the host loop ───────────────────────────────────────────────────────────────────
    def advance(self, ms: float):
        """Advance virtual time by `ms`; return the message types received. While talking, act like
        the real host loop and send every host period: the master's host-death watchdog trips within
        a few periods of silence once a motor is armed."""
        # Steps end at the next send: each monitor call costs ~50-150 ms of wall time whatever it
        # does, so stepping finer than the host acts only slows the console and the tests.
        got, end, eps = [], self.robot.vt_ms + ms, 1e-3        # eps: run_ms resolves 1 us
        while end - self.robot.vt_ms > eps:
            if self.talking and self.robot.vt_ms - self.last_send_ms >= self.host_period_ms - eps:
                self.send()
            step = end - self.robot.vt_ms
            if self.talking:
                step = min(step, self.last_send_ms + self.host_period_ms - self.robot.vt_ms)
            self.robot.run_ms(min(step, 250.0))
            got += self.drain()
        return got

    def send(self):
        P = self.P
        self.cmd_seq = self.cmd_seq % 65535 + 1
        slaves = []
        for s in self.robot.slaves:
            motors = [self.held.get((s.index, m.idx), dict(req=P.MOTOR_REQ_STOP)) for m in s.motors]
            slaves.append(dict(req=P.SLAVE_REQ_RESET if s.index in self.reset else P.SLAVE_REQ_NONE,
                               motors=motors))
        # Echo the newest telemetry cycle, as the real host does: the master counts a command
        # on_time only if it answers the latest cycle (firmware/common/include/cmd_mailbox.h).
        tm = self.tele()
        payload = P.pack_cmd_master(tm.cycle_id if tm else 0, self.cmd_seq, slaves)
        self.robot.send(P.encode_frame(P.USB_MSG_CMD, payload))
        self.last_send_ms = self.robot.vt_ms

    def drain(self):
        P = self.P
        self.buf += self.robot.take()
        got = []
        while True:
            raw = bytes(self.buf)
            r = P.decode_frame(self.buf)
            if r is None:
                return got
            t, _seq, pay, n = r
            del self.buf[:n]
            self.last[t], self.raws[t] = pay, raw[:n]
            got.append(t)

    # ── what the master reported ─────────────────────────────────────────────────────────────────
    def tele(self):
        """The newest tele_master_t (ctypes), or None."""
        P = self.P
        return P.parse_tele_master(self.last[P.USB_MSG_TELE]) if P.USB_MSG_TELE in self.last else None

    def slaves(self):
        """{slave index: SimpleNamespace(alive, state, ...)} from the newest telemetry."""
        tm = self.tele()
        if tm is None:
            return {}
        out = {}
        for s in range(min(tm.n_slaves, self.P.MAX_SLAVES)):
            sl = tm.slaves[s]
            b, spi, can = sl.status.boot, sl.status.spi, sl.status.can
            out[s] = SimpleNamespace(
                alive=tm.status.spi[s].alive, state=sl.state,
                state_name=self.P.SLAVE_STATE_NAMES.get(sl.state, sl.state), n_motors=sl.n_motors,
                found_mask=b.found_mask, unexpected_id=b.unexpected_id,
                zero_sta_fail_mask=b.zero_sta_fail_mask, version_fail_mask=b.version_fail_mask,
                cmd_crc_errors=spi.cmd_crc_errors, resyncs=spi.resyncs, tx_arm_fails=spi.tx_arm_fails,
                can_tx_errors=can.tx_errors, tec=can.tec, rec=can.rec, time_slave_us=sl.time_slave_us)
        return out

    def motors(self):
        """{(slave, motor index): SimpleNamespace} from the newest telemetry, in SI units."""
        P, tm = self.P, self.tele()
        if tm is None:
            return {}
        out = {}
        for s in range(min(tm.n_slaves, P.MAX_SLAVES)):
            sl = tm.slaves[s]
            for i in range(min(sl.n_motors, P.MAX_MOTORS_PER_SLAVE)):
                m, rs = sl.motors[i], sl.motors[i].rs
                age = (sl.time_slave_us - rs.time_slave_us) & 0xFFFFFFFF
                out[(s, i)] = SimpleNamespace(
                    state=m.state, state_name=P.MOTOR_STATE_NAMES.get(m.state, m.state),
                    fault=m.fault, fault_name=P.MOTOR_FAULT_NAMES.get(m.fault, m.fault),
                    flags=m.flags, last_applied_seq=m.last_applied_seq,
                    pos=rs.pos / P.POS_SCALE, vel=rs.vel / P.VEL_SCALE, tau=rs.tau / P.TAU_SCALE,
                    temp=rs.temp / P.TEMP_SCALE, rs_mode=rs.mode,
                    rs_mode_name=P.RS_MODE_NAMES.get(rs.mode, rs.mode), rs_fault_bits=rs.fault_bits,
                    rs_fault_word=rs.fault_word,
                    fb_age_us=0 if age >= 0x80000000 else age)   # feedback newer than the stamp = fresh
        return out

    # ── what the host asks for ───────────────────────────────────────────────────────────────────
    def targets(self, spec=None):
        """None (every motor) or 's.m' (slave.motor index) -> list of (slave, motor index)."""
        if spec in (None, "all"):
            return list(self.cfg)
        s, m = (int(x) for x in spec.split("."))
        return [(s, m)]

    def can_id(self, target):
        return self.cfg[target].can_id

    def hold(self, req: int, targets, pos=None):
        """Hold motor request `req` for `targets`. ENABLE streams a hold at `pos` (default: where each
        motor is now) with the config's default gains, sent explicitly as the real host does; STOP
        sends a zeroed mit. Drops a RESET asserted on those motors' slaves."""
        P, now = self.P, self.motors()
        for t in targets:
            if req == P.MOTOR_REQ_ENABLE:
                here = now[t].pos if t in now else 0.0
                self.held[t] = dict(req=req, pos=here if pos is None else pos,
                                    kp=self.cfg[t].kp, kd=self.cfg[t].kd)
            else:
                self.held[t] = dict(req=P.MOTOR_REQ_STOP)
            self.reset.discard(t[0])
        self.talking = True
        self.send()

    def assert_reset(self, slaves):
        """Assert SLAVE_REQ_RESET on `slaves` (every motor of them STOP) until something else is held."""
        for t in self.cfg:
            if t[0] in slaves:
                self.held[t] = dict(req=self.P.MOTOR_REQ_STOP)
        self.reset |= set(slaves)
        self.talking = True
        self.send()

    def release(self):
        """Stop sending: the host goes silent (the host-death watchdog's cue)."""
        self.held.clear()
        self.reset.clear()
        self.talking = False

    def reset_slaves(self, max_ms: float = 4000):
        """Slave reset as a host should run it: every motor STOP and SLAVE_REQ_RESET on every slave
        until each slave has finished a round, then drop the request and wait for every slave to
        leave RESETTING. Returns True if every motor came back DISABLED and fault-free.

        A round blocks the slave (~0.9 s: clear, id sweep, zero_sta, version) behind a RESETTING
        frame staged BEFORE it, which still shows the motors as they were. A round has finished when
        that slave's exchange stamp (tele_slave_t.time_slave_us) moves again: it is frozen while the
        slave blocks. Judging "clean" on the first RESETTING frame, as run_policy --reset-slaves
        does, drops the request mid-round whenever the motors were clean beforehand."""
        P = self.P
        everyone = {s.index for s in self.robot.slaves}
        self.assert_reset(everyone)
        first, done, t_end = {}, set(), self.robot.vt_ms + max_ms
        while self.robot.vt_ms < t_end and done != everyone:
            self.advance(self.host_period_ms)
            for i, sl in self.slaves().items():
                if sl.state == P.SLAVE_RESETTING:
                    first.setdefault(i, sl.time_slave_us)
                    if sl.time_slave_us != first[i]:
                        done.add(i)
        clean = done == everyone and all(m.state == P.MOTOR_DISABLED and not m.rs_fault_bits
                                         for m in self.motors().values())
        self.hold(P.MOTOR_REQ_STOP, list(self.cfg))
        # A slave that was not clean may have started one more round before the drop reached it.
        left = lambda: all(sl.state != P.SLAVE_RESETTING for sl in self.slaves().values())  # noqa: E731
        while self.robot.vt_ms < t_end + 1000 and not left():
            self.advance(self.host_period_ms)
        return clean and left()

    def boot(self, max_ms: float = 12000):
        """Run until every slave answers and has left SLAVE_BOOT; return the message types received."""
        P, got = self.P, []
        while self.robot.vt_ms < max_ms:
            got += self.advance(250)
            sl = self.slaves()
            if sl and all(x.alive and x.state != P.SLAVE_BOOT for x in sl.values()):
                break
        return got


class Jetson(cmd.Cmd):
    intro = "\nHand-driven Jetson. Virtual time is frozen; `help` lists commands; start with `boot`.\n"
    prompt = "jetson> "

    def __init__(self, robot: robosim.Robot):
        super().__init__()
        self.host = Host(robot)
        self.P = self.host.P
        self.robot = robot
        self.can_trace = False

    def advance(self, ms):
        got = self.host.advance(ms)
        if self.can_trace:
            self.print_can()
        return got

    def print_can(self):
        lines = []
        for s in self.robot.slaves:
            for m in s.motors:
                text = self.robot.on(s.name, f"sysbus.motor{m.can_id} TakeTrace")
                for x in text.splitlines():
                    if x.strip()[:1].isdigit():
                        t, rest = x.split(None, 1)
                        lines.append((float(t), s.name, rest))
        for t, name, rest in sorted(lines):
            print(f"  {name} {t:10.6f} {rest}")

    def summary(self, got):
        P = self.P
        counts = {}
        for t in got:
            counts[P.MSG_NAMES.get(t, t)] = counts.get(P.MSG_NAMES.get(t, t), 0) + 1
        print(f"[t={self.robot.vt_ms / 1000:8.3f} s] received: " +
              (", ".join(f"{k} x{v}" for k, v in counts.items()) or "nothing"))
        tm = self.host.tele()
        if not tm:
            return
        h = tm.status.host
        print(f"  cycle {tm.cycle_id}  robot {P.ROBOT_STATE_NAMES.get(tm.robot_state)}  host: lost {h.lost} "
              f"on_time {h.on_time} late {h.late} missing {h.missing} dup {h.duplicate}")
        flag_names = (("READY", P.MOTOR_FLAG_READY), ("REJECTED", P.MOTOR_FLAG_REQ_REJECTED),
                      ("STALE", P.MOTOR_FLAG_CMD_STALE), ("CLAMPED_POS", P.MOTOR_FLAG_CLAMPED_POS),
                      ("CLAMPED_TAU", P.MOTOR_FLAG_CLAMPED_TAU), ("CLAMPED_GAIN", P.MOTOR_FLAG_CLAMPED_GAIN),
                      ("SATURATED", P.MOTOR_FLAG_SATURATED))
        motors = self.host.motors()
        for s, sl in self.host.slaves().items():
            boot = (f"found {sl.found_mask:#04x} unexpected {sl.unexpected_id} "
                    f"zero_sta_fail {sl.zero_sta_fail_mask:#04x} version_fail {sl.version_fail_mask:#04x}")
            print(f"  slave {s}: {sl.state_name}{'' if sl.alive else ' (not answering)'}  boot: {boot}")
            for (ms, i), m in sorted(motors.items()):
                if ms != s:
                    continue
                flags = "|".join(n for n, b in flag_names if m.flags & b)
                print(f"    m{i}: {m.state_name:<9} fault={m.fault_name:<16} rs_mode={m.rs_mode_name:<5} "
                      f"pos={m.pos:+.4f} tau={m.tau:+.2f} fb_age={m.fb_age_us / 1000:.1f}ms" +
                      (f"  {flags}" if flags else ""))

    # ── commands ─────────────────────────────────────────────────────────────────────────────────
    def do_boot(self, arg):
        """boot -- run until every slave answers and has left BOOT (at most 12 s of virtual time).
        The master waits ~3 s before its first cycle. Each slave waits 2.5 s for the motors to power
        up, then sweeps every CAN id (~0.5 s) and checks each motor's zero_sta and firmware version."""
        self.summary(self.host.boot())

    def do_step(self, arg):
        """step [N] -- advance N master cycles (default 1) and show what arrived."""
        self.summary(self.advance((int(arg) if arg.strip() else 1) * self.host.cycle_ms))

    def do_run(self, arg):
        """run MS -- advance MS milliseconds of virtual time."""
        self.summary(self.advance(float(arg)))

    def do_tele(self, arg):
        """tele -- every field of the newest tele_master_t."""
        tm = self.host.tele()
        if not tm:
            return print("no telemetry yet -- `boot` first")
        for k in ("cycle_id", "time_master_us", "cmd_seq_active", "robot_state", "n_slaves"):
            print(f"  {k:16} {getattr(tm, k)}")
        print(f"  {'imu':16} {tm.imu}")
        for s in range(tm.n_slaves):
            sl = tm.slaves[s]
            print(f"  slave {s}: time_slave_us {sl.time_slave_us} state {sl.state} n_motors {sl.n_motors} {sl.status}")
            for i in range(sl.n_motors):
                print("    ", sl.motors[i])

    def do_status(self, arg):
        """status -- the master's and each slave's counters (status_master_t, status_slave_t)."""
        tm = self.host.tele()
        if not tm:
            return print("no telemetry yet -- `boot` first")
        st = tm.status
        print(f"  host:  {st.host}")
        print(f"  usb:   {st.usb}")
        for s in range(tm.n_slaves):
            print(f"  spi[{s}] (master side): {st.spi[s]}")
        print(f"  cycle_overruns {st.cycle_overruns}")
        for s, sl in self.host.slaves().items():
            print(f"  slave {s}: cmd_crc_errors {sl.cmd_crc_errors} resyncs {sl.resyncs} tx_arm_fails "
                  f"{sl.tx_arm_fails}  CAN tx_errors {sl.can_tx_errors} tec {sl.tec} rec {sl.rec}")

    def do_ping(self, arg):
        """ping -- send a PING (header only); the master echoes its seq. `step` to let it answer."""
        P = self.P
        frame = P.encode_frame(P.USB_MSG_PING)
        self.robot.send(frame)
        print(f"sent PING seq={struct.unpack('<HHHH', frame[:P.HDR_SIZE])[1]}")

    def do_cmd(self, arg):
        """cmd ENABLE|STOP [pos] [@s.m] | cmd RESET [@s] -- hold a request (default: every motor).
        ENABLE streams a hold at pos (rad; default: where each motor is now) with the config's
        default gains; STOP is a controlled stop (damp, then off).
        RESET asserts SLAVE_REQ_RESET on slave s (default: all), with its motors STOP: the slave
        clears every motor and re-runs its boot checks, accepted only while nothing is armed. Hold
        it until the slave shows RESETTING and clean, then `cmd STOP` to drop it.
        Held requests go out now and every host period while time advances, until `release`."""
        P = self.P
        a = arg.split()
        reqs = {"ENABLE": P.MOTOR_REQ_ENABLE, "STOP": P.MOTOR_REQ_STOP}
        if not a or a[0].upper() not in list(reqs) + ["RESET"]:
            return print("usage: cmd ENABLE|STOP [pos] [@s.m]   or   cmd RESET [@s]")
        target = next((x[1:] for x in a[1:] if x.startswith("@")), None)
        if a[0].upper() == "RESET":
            slaves = {s.index for s in self.robot.slaves} if target is None else {int(target.split(".")[0])}
            self.host.assert_reset(slaves)
            return print(f"holding SLAVE_REQ_RESET on slave(s) {sorted(slaves)} (cmd_seq {self.host.cmd_seq})")
        nums = [x for x in a[1:] if not x.startswith("@")]
        targets = self.host.targets(target)
        self.host.hold(reqs[a[0].upper()], targets, float(nums[0]) if nums else None)
        print(f"holding {a[0].upper()} for {', '.join(f'{s}.{m}' for s, m in targets)} "
              f"(cmd_seq {self.host.cmd_seq}); re-sent every {self.host.host_period_ms:.0f} ms while time advances")

    def do_release(self, arg):
        """release -- stop sending commands: the host goes silent (the host-death watchdog's cue)."""
        self.host.release()
        print("host is now silent")

    def do_motor(self, arg):
        """motor [@s.m] [ACTION] -- the emulated motor itself (ground truth, not what the firmware thinks).
        ACTION: unplug | plug | fault BIT (0 undervolt, 1 driver, 2 overtemp, 3 encoder, 4 stall,
        5 uncalibrated) | clear | refuse | accept | ignore-disable | obey-disable | load NM |
        zero-sta 0|1 | fw HEX (6 version bytes, e.g. 560002032407)
        zero-sta and fw are what the slave checks at boot and on every RESET round."""
        a = arg.split()
        target = self.host.targets(a.pop(0)[1:] if a and a[0].startswith("@") else "0.0")[0]
        slave, can_id = target[0], self.host.can_id(target)
        hooks = {"unplug": "Present false", "plug": "Present true", "clear": "ClearFaults",
                 "refuse": "RefuseEnable true", "accept": "RefuseEnable false",
                 "ignore-disable": "IgnoreDisable true", "obey-disable": "IgnoreDisable false"}
        valued = {"fault": "InjectFault {}", "load": "LoadTorque {}", "zero-sta": "ZeroSta {}",
                  "fw": 'FirmwareVersion "{}"'}
        if not a:
            print("  " + "  ".join(f"{k}={v}" for k, v in self.robot.motor(slave, can_id).items()))
            return
        if a[0] in hooks:
            action = hooks[a[0]]
        elif a[0] in valued and len(a) == 2:
            action = valued[a[0]].format(a[1])
        else:
            return print(self.do_motor.__doc__)
        self.robot.motor_do(slave, can_id, action)
        print(f"  motor{can_id} on {self.robot.slaves[slave].name}: {action}")

    def do_can(self, arg):
        """can on|off -- print every CAN frame to and from the emulated motors after each step, like
        candump: virtual time (s), motor id, > to the motor / < from it, type, raw id, data, decoded.
        Only frames for configured ids show: the boot sweep's probes of other ids reach no model."""
        on = arg.strip().lower() != "off"
        for s in self.robot.slaves:
            for m in s.motors:
                self.robot.on(s.name, f"sysbus.motor{m.can_id} Trace {'true' if on else 'false'}")
                self.robot.on(s.name, f"sysbus.motor{m.can_id} TakeTrace")
        self.can_trace = on
        print(f"  CAN trace {'on' if on else 'off'}")

    def do_wire(self, arg):
        """wire -- the SPI bridge's own counters per slave (what the wire did, not what firmware counted)."""
        for w in self.robot.wire():
            print("  " + "  ".join(f"{k}={v}" for k, v in w.items()))

    def do_frame(self, arg):
        """frame [tele|ping] -- the 8-byte header of the newest such frame, field by field."""
        P = self.P
        t = {"tele": P.USB_MSG_TELE, "ping": P.USB_MSG_PING}.get(arg.strip() or "tele")
        raw = self.host.raws.get(t)
        if not raw:
            return print("  none received yet")
        typ, seq, n, crc = struct.unpack("<HHHH", raw[:P.HDR_SIZE])
        print("  bytes   ", raw[:P.HDR_SIZE].hex(" "))
        print(f"  type     {typ} ({P.MSG_NAMES.get(typ, '?')})")
        print(f"  seq      {seq}  (sender's frame counter; a PING reply echoes the request's)")
        print(f"  len      {n}  (payload bytes; frame = {P.HDR_SIZE + n} B)")
        print(f"  crc16    {crc:#06x}  (CCITT over the header with crc16 = 0, then the payload)")

    def do_hex(self, arg):
        """hex -- hex dump of the newest telemetry payload."""
        pay = self.host.last.get(self.P.USB_MSG_TELE, b"")
        for i in range(0, len(pay), 16):
            print(f"  {i:04x}  {pay[i:i + 16].hex(' ')}")

    def do_junk(self, arg):
        """junk [N] -- send N garbage bytes (default 7); watch rx_discarded_bytes in `status`."""
        n = int(arg) if arg.strip() else 7
        self.robot.send(bytes([0xA5] * n))
        print(f"sent {n} x 0xA5")

    def do_mon(self, arg):
        """mon COMMAND -- pass a command straight to the Renode monitor, e.g.
        `mon mach set "slave0"; sysbus.motor1 Status` or `mon mach set "master"; cpu PC`."""
        try:
            print(self.robot.monitor(arg))
        except RuntimeError as e:
            print(e)

    def do_quit(self, arg):
        """quit -- stop Renode and exit."""
        return True
    do_EOF = do_quit

    def emptyline(self):
        pass


def main(argv=None, console=Jetson):
    ap = argparse.ArgumentParser(description="hand-driven Jetson console")
    ap.add_argument("--setup", help="configs/<setup> (default: $SOCCER_SETUP, else configs/active)")
    a = ap.parse_args(argv)
    print("starting Renode (compiling the C# peripherals takes a few seconds)...")
    with robosim.Robot(a.setup) as robot:
        console(robot).cmdloop()


if __name__ == "__main__":
    main()
