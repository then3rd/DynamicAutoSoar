"""SITL end-to-end (P3). Opt-in: `uv run pytest -m sitl` with a built ArduPilot at $AP or external/ardupilot.

Runs tools/run_sitl.sh headless (real ArduPlane, ds_soar.lua and rate loops on the 6DOF ridge physics) and flies
it over MAVLink as a pilot would: FBWA climb-out under power, engage from above and upwind of the crest, at least
5 loops, then leave: a mode change must release at once, the main switch to MID must slow down first, then release (DS_RIDGE 0) or
ridge soar, from where LAND comes down and holds. Loops are counted from the script's own DSL log records."""

import math
import os
import signal
import subprocess
import time
from pathlib import Path

import pytest

os.environ.setdefault("MAVLINK20", "1")  # before mavutil is imported, for this and the other test modules
from pymavlink import mavutil

ROOT = Path(__file__).resolve().parents[2]
AP = Path(os.environ.get("AP", ROOT / "external" / "ardupilot"))
FBWA, LOITER = 5, 12
DIR_FN = 301  # aux function of the direction switch, on RC10
LAND_ALT = -1.3  # LAND holds here, m rel. crest: DS_LAND_H above the landing point of gluesim.write_site
IGNORE = 65535  # RC_CHANNELS_OVERRIDE: leave this channel alone
WALL_LIMIT = 400  # s, whole flight
LOOPS = 5
VC = 16  # DS_VC default

pytestmark = pytest.mark.sitl


class Pilot:
    """Sticks, DS switch and telemetry. Time limits are in simulated seconds, bounded by WALL_LIMIT."""

    def __init__(self):
        self.m = mavutil.mavlink_connection("udpin:127.0.0.1:14550", source_system=255)
        self.end = time.monotonic() + WALL_LIMIT
        self.t = self.turns = 0.0
        self.roll = self.pitch = 0.0  # stick, -1..1
        self.thr, self.sw = 1000, 1000
        self.dir_sw = 0  # RC10, 0 = not sent
        self.land_sw = 1000  # RC11
        self.auto = None  # (heading deg, height m, airspeed m/s) to fly with the sticks and throttle, or None
        self.yaw = self.pos = self.tas = self.ack = None
        self.texts, self.track = [], []

    def pump(self):
        x = self.m.recv_match(blocking=True, timeout=10)
        assert x is not None, f"SITL went silent; texts: {self.texts}"
        assert time.monotonic() < self.end, f"wall time limit; texts: {self.texts}"
        kind = x.get_type()
        if kind == "STATUSTEXT":
            self.texts.append(x.text)
            print(f"{self.t:6.1f} {x.text}")
        elif kind == "LOCAL_POSITION_NED":
            self.pos = (x.x, x.y, -x.z)
        elif kind == "VFR_HUD":
            self.tas = x.airspeed
        elif kind == "COMMAND_ACK":
            self.ack = x
        elif kind == "ATTITUDE":
            yaw = math.degrees(x.yaw)
            if self.yaw is not None:
                self.turns += ((yaw - self.yaw + 180) % 360 - 180) / 360
            self.t, self.yaw = x.time_boot_ms * 1e-3, yaw
            if self.pos and self.tas is not None:
                self.track.append((self.t, *self.pos, self.tas, math.degrees(x.roll), math.degrees(x.pitch)))
            if self.auto and self.pos and self.tas is not None:
                heading, h, tas = self.auto
                self.roll = max(-0.7, min(0.7, ((heading - yaw + 180) % 360 - 180) / 60))
                self.pitch = max(-0.6, min(0.9, (h - self.pos[2]) / 15))
                self.thr = round(max(1000, min(2000, 1250 + 100 * (tas - self.tas))))
            self.m.mav.rc_channels_override_send(
                1, 1, round(1500 + 500 * self.roll), round(1500 + 500 * self.pitch), self.thr, 1500,
                *[IGNORE] * 4, self.sw, self.dir_sw, self.land_sw, *[0] * 7)

    def until(self, cond, limit, what):
        t0 = self.t
        while not cond():
            self.pump()
            assert self.t - t0 < limit, f"no {what} in {limit} s; t={self.t} pos={self.pos} texts: {self.texts}"

    def said(self, text, limit, since=0):
        self.until(lambda: any(text in s for s in self.texts[since:]), limit, repr(text))

    def arm(self):
        self.ack = None
        self.m.mav.command_long_send(1, 1, mavutil.mavlink.MAV_CMD_COMPONENT_ARM_DISARM, 0, 1, 0, 0, 0, 0, 0, 0)
        self.until(lambda: self.ack, 10, "arming reply")
        return self.ack.result == 0


    def set_param(self, name, value):
        self.m.mav.param_set_send(1, 1, name.encode(), value, mavutil.mavlink.MAV_PARAM_TYPE_REAL32)


def fly(pilot, leave, dirn):
    p = pilot
    assert p.m.wait_heartbeat(timeout=60), "no heartbeat"
    p.m.mav.request_data_stream_send(1, 1, mavutil.mavlink.MAV_DATA_STREAM_ALL, 10, 1)
    p.said("SITL: DS params set", 30)
    p.said("DS: site", 60)
    if leave == "mid":
        p.set_param("DS_RIDGE", 0)
    if dirn < 0:  # direction switch low, against DS_DIRN 1
        p.set_param("RC10_OPTION", DIR_FN)
        p.set_param("DS_DIR_FN", DIR_FN)
        p.dir_sw = 1000
    p.m.mav.set_mode_send(1, mavutil.mavlink.MAV_MODE_FLAG_CUSTOM_MODE_ENABLED, FBWA)
    t0 = p.t
    while not p.arm():  # the EKF needs a while to pass the arming checks
        assert p.t - t0 < 60, f"cannot arm: {p.texts}"
        p.until(lambda t1=p.t: p.t > t1 + 2, 10, "telemetry")
    # climb out into the wind, come back to the crest, then hands off, power off and engage
    p.auto = 270 + 30 * dirn, 40, 28  # to come back along the crest the way the loop turns: the other way is refused
    p.until(lambda: p.pos[2] > 35, 40, "climb")

    def near_crest():  # aim a little upwind of it (the EKF origin, 5 m upwind of the crest)
        n, e = -p.pos[0], -20 - p.pos[1]
        p.auto = math.degrees(math.atan2(e, n)), 40, 28
        return math.hypot(n, e) < 40

    p.until(near_crest, 60, "return to the crest")
    print(f"{p.t:6.1f} engaging at N {p.pos[0]:.0f} E {p.pos[1]:.0f} h {p.pos[2]:.0f} m, {p.tas:.0f} m/s")
    p.auto, p.roll, p.pitch, p.thr, p.sw = None, 0, 0, 1000, 2000
    p.said("DS: turning " + ("clockwise" if dirn > 0 else "counter-clockwise"), 5)
    p.said("DS: LOOP", 20)
    n, turns = len(p.texts), p.turns
    p.until(lambda: abs(p.turns - turns) > LOOPS + 1.5 or any("DS:" in s for s in p.texts[n:]), 120, "loops")
    assert not any("DS:" in s for s in p.texts[n:]), f"left LOOP after {p.turns - turns:.1f} turns: {p.texts[n:]}"
    print(f"{p.t:6.1f} {p.turns - turns:+.1f} turns")
    assert (p.turns - turns) * dirn > LOOPS
    if leave == "mode":
        p.m.mav.set_mode_send(1, mavutil.mavlink.MAV_MODE_FLAG_CUSTOM_MODE_ENABLED, LOITER)
        p.said("DS: released (mode)", 5, since=n)
        return
    p.sw, tas0 = 1500, p.tas
    p.said("DS: EXIT (pilot)", 2, since=n)
    t0 = p.t
    if leave == "land":
        p.said("DS: RIDGE (pilot)", 21, since=n)
        t1 = p.t
        p.until(lambda: p.t > t1 + 60, 70, "telemetry")
        p.land_sw, t2 = 2000, p.t
        p.said("DS: LAND (land switch)", 2, since=n)
        p.said("holding: take over", 60, since=n)
        t3 = p.t
        p.until(lambda: p.t > t3 + 60, 70, "telemetry")
        assert not any("released" in s for s in p.texts[n:]), p.texts[n:]
        for name, a, b in (("ridge", t1 + 20, t2), ("hold", t3 + 20, p.t)):
            x = [x for x in p.track if a <= x[0] <= b]
            print(f"{name}: h {min(x[3] for x in x):.0f}..{max(x[3] for x in x):.0f} E {min(x[2] for x in x):.0f}.."
                  f"{max(x[2] for x in x):.0f} N {min(x[1] for x in x):.0f}..{max(x[1] for x in x):.0f} "
                  f"tas {min(x[4] for x in x):.1f}..{max(x[4] for x in x):.1f}")
            assert max(x[2] for x in x) < 0 and min(x[4] for x in x) > 0.8 * VC
        hold = [x[3] for x in p.track if x[0] > t3 + 20]
        assert abs(sum(hold) / len(hold) - LAND_ALT) < 8
        p.sw = 1000
        p.said("DS: released (switch)", 2, since=n)
        return
    p.said("DS: released (pilot)", 21, since=n)
    t1 = p.t
    p.until(lambda: p.t > t1 + 5, 10, "telemetry")  # sticks centred: FBWA glides on
    last = [x for x in p.track if t1 - 1 < x[0] <= t1]  # t, N, E, h, tas, roll, pitch
    (ta, *_, ha, _, _, _), (tb, _, east, hb, tas, roll, _) = last[0], last[-1]
    path = math.degrees(math.atan2((hb - ha) / (tb - ta), tas))
    print(f"exit: {t1 - t0:.1f} s, {tas0:.1f} -> {tas:.1f} m/s, h {hb:.0f} m, E {east:.0f} m, "
          f"path {path:.1f}, roll {roll:.1f} deg")
    assert 1.2 * VC < tas < 1.65 * VC and abs(path) < 10 and abs(roll) < 10
    assert hb > 25 and east < 30  # height in hand, not down in the lee (wind from the west)
    after = [x for x in p.track if x[0] > t1]
    assert all(VC < x[4] < 2 * VC and abs(x[5]) < 20 and x[3] > 20 for x in after)


@pytest.mark.skipif(not (AP / "build" / "sitl" / "bin" / "arduplane").exists(), reason="ArduPlane SITL not built")
@pytest.mark.parametrize("leave, dirn", [("mode", 1), ("mid", 1), ("mid", -1), ("land", 1)])
def test_sitl_loops(tmp_path, leave, dirn):
    env = dict(os.environ, AP=str(AP), HEADLESS="1", SPEEDUP="20", WORK=str(tmp_path))
    pilot = Pilot()
    with open(tmp_path / "run_sitl.log", "w") as log:
        sitl = subprocess.Popen([ROOT / "tools" / "run_sitl.sh"], env=env, stdout=log, stderr=log,
                                start_new_session=True)
        try:
            fly(pilot, leave, dirn)
        finally:
            sitl.terminate()
            try:
                sitl.wait(20)
            finally:
                try:  # the script cleans up after itself; this is for when it could not
                    os.killpg(sitl.pid, signal.SIGKILL)
                    leftover = True
                except ProcessLookupError:
                    leftover = False
                pilot.m.close()
    assert not leftover, "run_sitl.sh left processes behind"
    log = mavutil.mavlink_connection(str(next((tmp_path / "logs").glob("*.BIN"))))
    loops = []
    while (r := log.recv_match(type="DSL")) is not None:
        loops.append(r)
        print(f"loop {r.N}: V={r.V:.1f} m/s  E={r.E:.1f} m  n_pk={r.Npk:.1f}  R={r.R:.1f} m")
    assert len(loops) >= LOOPS
    assert min(r.V for r in loops[-LOOPS:]) > 25
