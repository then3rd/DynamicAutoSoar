"""PicaSim bridge against a fake PicaSim: its text protocol over TCP in front of our own 6DOF and ridge wind."""

import math
import os
import socket
import struct
import threading
import tty
from pathlib import Path

import lupa
import numpy as np
import pytest

from dsoar.sim import picasim as ps
from dsoar.sim.closedloop import site_table
from dsoar.sim.glider import quat_from_euler, quat_to_dcm
from dsoar.sim.glider6dof import Airframe6, Glider6
from dsoar.sim.luahost import LuaHost
from dsoar.sim.windfield import RidgeWind

F = ps.FLIP


def telemetry(p, R, v, wind, agl) -> str:
    """Format a NED state the way PicaSim does (x, y, z-up; body x forward, y left, z up)."""
    B = F[:, None] * R * F
    vals = (p * F, B[:, 0], B[:, 2], v * F, (wind - v) * F)
    a, x, z, vv, w = (" ".join(f"{c:.6f}" for c in q) for q in vals)
    return f"Agent 0 Telemetry time 0.0 pos {a} faceDir {x} upDir {z} alt {agl:.6f} vel {vv} wind {w}\n"


class FakePicaSim(threading.Thread):
    """Sends 4 physics steps per frame, then waits for the sticks, so runs are deterministic."""

    def __init__(self, wf, speed=15.0):
        super().__init__(daemon=True)
        self.wf, self.seen, self.speed, self.paused, self.launches = wf, set(), speed, False, 0
        self.srv = socket.create_server(("127.0.0.1", 0))
        self.port = self.srv.getsockname()[1]
        self.u = np.zeros(3)
        self.launch()

    def launch(self):
        lee = self.wf.lee_unit()
        p = -25 * lee - np.array([0, 0, 70.0])
        yaw = math.radians(self.wf.dir_from)
        v = self.speed * np.array([math.cos(yaw), math.sin(yaw), 0]) + self.wf.wind(p)
        self.g = Glider6(Airframe6(), self.wf, p, v, quat_from_euler(0, 0, yaw))

    def handle(self, line):
        w = line.split()
        self.seen.add(w[0])
        if w[0] == "reset":
            self.launch()
            self.launches += 1
        elif w[0] in ("pause", "unpause"):
            self.paused = w[0] == "pause"
        elif w[0] == "control":
            self.u[int(w[1])] = float(w[2])
            return int(w[1]) == ps.RUD
        return False

    def run(self):
        conn, _ = self.srv.accept()
        rx = conn.makefile()
        defl = np.radians(Airframe6().defl_max_deg)
        relaunched = False
        try:
            while True:
                msg = ""
                for _ in range(4):
                    self.g.step(ps.DT, self.u * defl)
                    s = self.g.sensors()
                    msg += telemetry(s["p"], s["R"], s["v"], s["wind"], float(self.wf.above_ground(s["p"])))
                conn.sendall(msg.encode())
                if "reset" not in self.seen:
                    while "reset" not in self.seen:
                        self.handle(rx.readline())
                elif "control" in self.seen or relaunched:
                    while not self.handle(rx.readline()):
                        pass
                else:  # the client reads two frames after a relaunch before it moves the sticks
                    relaunched = True
                while self.paused:
                    self.handle(rx.readline())
        except (OSError, IndexError):  # client closed
            pass


def test_parse_round_trip():
    R = quat_to_dcm(quat_from_euler(0.5, -0.3, 2.0))
    p, v, wind = np.array([10.0, -20, -30]), np.array([5.0, 6, -7]), np.array([1.0, 2, 3])
    s = ps.parse(telemetry(p, R, v, wind, 12.0))
    assert np.allclose(s.p, p) and np.allclose(s.v, v) and np.allclose(s.va, v - wind)
    assert np.allclose(s.R, R, atol=1e-5) and s.agl == 12.0
    assert ps.parse("Agent 0 Telemetry time") is None


def test_estimator_rates_and_specific_force():
    w = np.array([1.0, -0.5, 0.3])
    a = np.array([0.0, 2.0, 0.0])
    R, out = np.eye(3), []
    for i in range(6):
        out.append(ps.Sample(np.zeros(3), R, a * i * ps.DT, np.zeros(3), 9.0))
        q = np.concatenate([[1.0], w * ps.DT / 2])
        R = R @ quat_to_dcm(q / np.linalg.norm(q))
    west, f = ps.Estimator().update(out)
    assert np.allclose(west, w, atol=0.01)
    assert np.allclose(f, out[-1].R.T @ (a - [0, 0, ps.G]))


def test_survey_finds_oblique_crest():
    n, cell, normal = 201, 5.0, math.radians(20)  # crest normal 20 deg off the wind, which blows toward -x
    x = (np.arange(n) - 100) * cell
    X, Y = np.meshgrid(x, x, indexing="ij")
    s = -(X * math.cos(normal) + Y * math.sin(normal))
    site = ps.survey(100 - 0.8 * np.abs(s - 10), cell, (0.0, 0.0), 11.0, 0.0)
    assert site.dir_from == pytest.approx(0.0, abs=1e-6)
    assert site.lee_az == pytest.approx(160.0, abs=3)  # toward -x, -y in PicaSim = south-east in NED
    assert -site.crest[2] == pytest.approx(100.0, abs=3)
    prof = dict(map(tuple, site.profile))
    assert prof[0.0] == pytest.approx(0, abs=3) and prof[100.0] == pytest.approx(-80, abs=6)


def test_closed_loop_over_protocol():
    wf = RidgeWind(W=11.0, seed=1)
    fake = FakePicaSim(wf)
    fake.start()
    t = site_table(wf)
    site = ps.Site(np.zeros(3), t["lee_az"], t["profile"], 11.0, wf.dir_from)
    link = ps.Link(port=fake.port)
    try:
        res = ps.run(link, site, {"VC": 16, "LDMAX": 20}, T=75.0, h_engage=25.0)
    finally:
        link.close()
    assert not res.crashed
    assert "LOOP" in [n for _, n, _ in res.transitions]
    assert res.n_loops >= 3
    assert res.rms_path < 0.08
    assert ps.wobble(res.rows)["p"] < 25


def test_vehicle_ridge_soaring_leads_to_ds():
    wf = RidgeWind(W=11.0, seed=1)
    fake = FakePicaSim(wf)
    fake.start()
    t = site_table(wf)
    site = ps.Site(np.zeros(3), t["lee_az"], t["profile"], 11.0, wf.dir_from)
    link = ps.Link(port=fake.port)
    try:
        res = ps.run(link, site, {"VC": 16, "LDMAX": 20, "RIDGE": 1}, T=90.0, h_engage=20.0)
    finally:
        link.close()
    names = [n for _, n, _ in res.transitions]
    assert not res.crashed
    assert names[0] == "RIDGE" and "SEEK" in names and "LOOP" in names


class ScriptedRadio:
    """Runs a generator of Radio values, one per read; it can look at the log lines so far."""

    def __init__(self, script):
        self.log, self.said = [], []
        self.it = script(self.log)

    def read(self):
        return next(self.it, None)

    def say(self, *sounds):
        self.said += sounds


def fly_rc(script, T=60.0):
    wf = RidgeWind(W=11.0, seed=1)
    fake = FakePicaSim(wf, speed=25.0)
    fake.start()
    t = site_table(wf)
    site = ps.Site(np.zeros(3), t["lee_az"], t["profile"], 11.0, wf.dir_from, (-30.0, 0.0))
    link, rc = ps.Link(port=fake.port), ScriptedRadio(script)
    try:
        return ps.run(link, site, {"VC": 16, "LDMAX": 20}, T=T, log=rc.log.append, rc=rc), rc.log, fake, rc.said
    finally:
        link.close()


def until(log, text, radio):
    while not any(text in x for x in log):
        yield radio


def test_rc_warns_without_launch_switch():
    def script(log):
        yield ps.Radio()
        yield from until(log, "DS is off", ps.Radio(ds=2))

    wf = RidgeWind(W=11.0, seed=1)
    fake = FakePicaSim(wf)
    fake.handle = lambda line, h=fake.handle: line != "pause\n" and h(line)  # as if PicaSim's own play button was used
    fake.start()
    link, rc = ps.Link(port=fake.port), ScriptedRadio(script)
    t = site_table(wf)
    try:
        res = ps.run(link, ps.Site(np.zeros(3), t["lee_az"], t["profile"], 11.0, wf.dir_from), {}, log=rc.log.append, rc=rc)
    finally:
        link.close()
    assert sum("DS is off" in x for x in rc.log) == 1 and not res.rows


def test_rc_launch_and_sticks():
    sticks = (0.1, -0.2, 0.3)

    def script(log):
        yield from [ps.Radio(launch=True)] * 5  # switch left on at the start: no launch
        yield from [ps.Radio()] * 5
        assert not any("launched" in x for x in log)
        yield from [ps.Radio(sticks, launch=True)] * 40

    res, log, fake, _ = fly_rc(script)
    assert sum("launched" in x for x in log) == 1 and fake.launches == 2  # one to put it at the launch point
    assert res.rows and all((r["ail"], r["ele"], r["rud"]) == sticks for r in res.rows)


@pytest.mark.parametrize("dirn", [1, -1])
def test_rc_engage_direction_and_exit(dirn):
    def script(log):
        yield ps.Radio()
        yield from until(log, "launched", ps.Radio(launch=True))
        yield from [ps.Radio()] * 5
        yield from until(log, "LOOP", ps.Radio(ds=2, dirn=dirn))
        yield from [ps.Radio(ds=2, dirn=-dirn)] * 100  # only read at engagement
        yield from until(log, "RIDGE (pilot)", ps.Radio(ds=1, dirn=dirn))
        yield from until(log, "LAND", ps.Radio(ds=1, land=True))
        yield from until(log, "STANDBY", ps.Radio(land=True))

    res, log, _, said = fly_rc(script)
    trans = [(n, r) for _, n, r in res.transitions]
    if trans[0] == ("SEEK", "waiting for DS: direction"):  # depends on the heading when the switch goes high
        trans.pop(0)
    assert trans == [
        ("ENTRY", "engage"), ("LOOP", "captured"), ("EXIT", "pilot"), ("RIDGE", "pilot"),
        ("LAND", "land switch"), ("STANDBY", "switch")]
    calls = ["fm-lch", "manual", "active", "right" if dirn > 0 else "left", "SCRIPTS/YAAPU/circle", "deact", "SCRIPTS/INAV/soarng",
             "landin", "manual"]
    assert [x for x in said if x in calls] == calls
    assert said[:said.index("active")].count("auto") == 1 and sum("MANUAL off" in x for x in log) == 1
    assert any(x.endswith("turning " + ("clockwise" if dirn > 0 else "counter-clockwise")) for x in log)


@pytest.mark.parametrize("release, why", [(ps.Radio(ds=0), "switch"), (ps.Radio((0.0, 0.6, 0.0), ds=2), "stick")])
def test_rc_release(release, why):
    def script(log):
        yield ps.Radio()
        yield ps.Radio(launch=True)
        yield from [ps.Radio()] * 5
        yield from until(log, "ENTRY", ps.Radio(ds=2))
        yield from [ps.Radio(ds=2)] * 20
        yield from [release] * 10

    res, *_ = fly_rc(script)
    assert [(n, r) for _, n, r in res.transitions] == [("ENTRY", "engage"), ("STANDBY", why)]
    assert (res.rows[-1]["ail"], res.rows[-1]["ele"]) == release.sticks[:2]


def test_rc_crash_and_launch_with_the_switch_up():
    def script(log):
        yield ps.Radio()
        yield ps.Radio(launch=True)
        yield from until(log, "down:", ps.Radio((0.0, 0.2, 0.0)))
        yield from [ps.Radio(ds=2)] * 5
        log.clear()
        yield ps.Radio(ds=2, launch=True)
        yield from until(log, "LOOP", ps.Radio(ds=2))  # hands off

    res, log, fake, said = fly_rc(script)
    assert fake.launches == 3 and not res.crashed
    names = [n for _, n, _ in res.transitions]
    assert names[0] == "RIDGE" and names[-2:] == ["ENTRY", "LOOP"]
    assert "AUTO" in log[0] and "auto" in said and not any("MANUAL off" in x for x in log)  # it never was manual


def test_rc_says_when_it_stays_manual():
    def script(log):
        yield ps.Radio()
        yield ps.Radio(ds=2, launch=True)
        yield from until(log, "MANUAL", ps.Radio((0.0, 0.6, 0.0), ds=2))  # takes over during the launch
        yield from until(log, "still MANUAL", ps.Radio(ds=2))

    res, log, _, said = fly_rc(script)
    assert any("low, then up again" in x for x in log)
    assert said.count("manual") >= 2 and "warnng" in said
    assert not res.transitions


def test_joystick_channels(monkeypatch, tmp_path):
    raw = [0, 512, 1024, 2047, 2047, 1024, 0, 2047]  # CH1-8, of 0..2047

    def ioctl(dev, req, buf):
        assert req >> 8 == 0x801845 and len(buf) == 24
        return struct.pack("6i", raw[(req & 0xFF) - 0x40], 0, 2047, 0, 0, 0)

    monkeypatch.setattr(ps.fcntl, "ioctl", ioctl)
    path = tmp_path / "js"
    path.touch()
    r = ps.Joystick(path=str(path)).read()
    assert r.sticks == pytest.approx((-1, -0.5, 1), abs=1e-2)
    assert (r.ds, r.dirn, r.launch, r.land) == (2, 0, False, True)
    js = ps.Joystick((-1, 2, 4, -5, 7, 8, 7), str(path))
    r = js.read()
    assert r.sticks[0] == 1 and (r.ds, r.dirn, r.launch, r.land) == (0, -1, True, False)
    js.stop = True
    assert js.read() is None
    with pytest.raises(SystemExit):
        ps.Joystick((1, 2, 3))


def test_calls_cover_the_state_machine():
    names = LuaHost().require("ds/fsm").NAMES
    assert set(ps.STATE_CALLS) == set(names.values())
    assert ps.reason_call("not ready: slow") == ("low", "speed")
    assert ps.reason_call("path error, 3 tries") == ("SCRIPTS/INAV/lost",)
    assert ps.reason_call("switch") == ()


def test_serial_radio_with_the_radio_script():
    """The real radio script in Lua, joined to SerialRadio by a pseudo terminal."""
    master, slave = os.openpty()
    tty.setraw(slave)
    os.set_blocking(master, False)
    played, lua = [], lupa.LuaRuntime()
    g = lua.globals()

    def serial_read():  # as in EdgeTX: up to a newline, or what there is
        out = b""
        while not out.endswith(b"\n"):
            try:
                out += os.read(master, 1)
            except BlockingIOError:
                break
        return out.decode()

    raw = [-1024, -512, 0, 1024, 1024, 0, -1024, 1024]
    g.getOutputValue = lambda i: raw[i]
    g.serialWrite = lambda s: os.write(master, s.encode())
    g.serialRead, g.playFile = serial_read, played.append
    run = lua.execute((Path(__file__).parents[1] / "radio/SCRIPTS/FUNCTIONS/dsoar.lua").read_text()).run
    opened = threading.Event()

    def radio():
        while not opened.wait(0.02):
            run()

    th = threading.Thread(target=radio)
    th.start()
    try:
        rc = ps.open_radio((1, 2, 4, 5, 6, 7, 8), os.ttyname(slave))
    finally:
        opened.set()
        th.join()
    assert isinstance(rc, ps.SerialRadio)
    r = rc.read()
    assert r.sticks == (-1, -0.5, 1) and (r.ds, r.dirn, r.launch, r.land) == (2, 0, False, True)
    rc.say("low", "speed")
    os.write(slave, b"SCRIPTS/par")  # a name that arrives in two parts
    run()
    os.write(slave, b"t.wav\n")
    run()
    assert played == ["low.wav", "speed.wav", "SCRIPTS/part.wav"]
    rc.port.reset_input_buffer()
    rc.t -= 5  # the script stopped
    assert rc.read() is None
    rc.port.close()
    os.close(master)
    os.close(slave)
