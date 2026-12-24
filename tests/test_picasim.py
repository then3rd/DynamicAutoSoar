"""PicaSim bridge against a fake PicaSim: its text protocol over TCP in front of our own 6DOF and ridge wind."""

import math
import socket
import threading

import numpy as np
import pytest

from dsoar.sim import picasim as ps
from dsoar.sim.closedloop import site_table
from dsoar.sim.glider import quat_from_euler, quat_to_dcm
from dsoar.sim.glider6dof import Airframe6, Glider6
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

    def __init__(self, wf):
        super().__init__(daemon=True)
        self.wf, self.seen = wf, set()
        self.srv = socket.create_server(("127.0.0.1", 0))
        self.port = self.srv.getsockname()[1]
        self.u = np.zeros(3)
        self.launch()

    def launch(self):
        lee = self.wf.lee_unit()
        p = -25 * lee - np.array([0, 0, 70.0])
        yaw = math.radians(self.wf.dir_from)
        v = 15 * np.array([math.cos(yaw), math.sin(yaw), 0]) + self.wf.wind(p)
        self.g = Glider6(Airframe6(), self.wf, p, v, quat_from_euler(0, 0, yaw))

    def handle(self, line):
        w = line.split()
        self.seen.add(w[0])
        if w[0] == "reset":
            self.launch()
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
