"""Sensor error model, and the closed loop flown on imperfect data."""

import math

import numpy as np
import pytest

from dsoar.sim.closedloop import Scenario, run
from dsoar.sim.glider import quat_from_euler, quat_to_dcm
from dsoar.sim.sensors import SensorErrors, SensorModel

DT = 0.02
KEYS = ("p", "v", "q", "f_body", "tas")
Q = quat_from_euler(1.0, 0.2, -2.0)


def truth(i=0):
    """Straight flight at 40 m/s north."""
    return {"p": np.array([40.0 * i * DT, 5.0, -50.0]), "v": np.array([40.0, 0.0, 0.0]), "q": Q,
            "R": quat_to_dcm(Q), "f_body": np.array([0.0, 0.0, -30.0]), "tas": 40.0 + i * DT}


def errors(**kw):
    """All errors zero except the given ones."""
    none = (0, 0, 0)
    zero = {"pos_noise": none, "pos_bias": none, "vel_noise": none, "vel_bias": none, "att_noise": 0,
            "att_bias": none, "acc_noise": 0, "acc_bias": 0, "tas_noise": 0, "tas_scale": 0, "latency": 0}
    return SensorErrors(**{**zero, **kw})


def test_off_is_exact_passthrough():
    m = SensorModel(0.0, DT)
    for i in range(20):
        s = truth(i)
        out = m.apply(s)
        assert all(np.array_equal(out[k], truth(i)[k]) for k in (*KEYS, "R"))


def test_same_seed_reproduces():
    a, b, c = (SensorModel(1.0, DT, seed) for seed in (4, 4, 5))
    for i in range(20):
        x, y, z = (m.apply(truth(i)) for m in (a, b, c))
        assert all(np.array_equal(x[k], y[k]) for k in KEYS)
        assert not any(np.array_equal(x[k], z[k]) for k in KEYS)


def test_attitude_stays_a_rotation():
    m = SensorModel(3.0, DT)
    for i in range(500):
        out = m.apply(truth(i))
        assert np.linalg.norm(out["q"]) == pytest.approx(1.0, abs=1e-12)
        assert np.allclose(quat_to_dcm(out["q"]), out["R"], atol=1e-9)


def test_latency_delays_only_position_velocity_airspeed():
    m = SensorModel(1.0, DT, err=errors(latency=0.06))
    for i in range(10):
        s = {**truth(i), "f_body": np.array([0.0, 0.0, -float(i)])}
        out, old = m.apply(s), truth(max(i - 3, 0))
        assert np.allclose(out["p"], old["p"]) and out["tas"] == pytest.approx(old["tas"])
        assert np.array_equal(out["f_body"], s["f_body"])


@pytest.mark.parametrize("scale", [1.0, 2.0])
def test_white_noise_statistics(scale):
    e = errors(pos_noise=(0.02, 0.02, 0.04), vel_noise=(0.1, 0.1, 0.15), att_noise=0.3, acc_noise=0.5,
               tas_noise=0.5)
    m, s = SensorModel(scale, DT, err=e), truth()
    out = [m.apply(s) for _ in range(5000)]
    for k, sigma in (("p", e.pos_noise), ("v", e.vel_noise), ("f_body", e.acc_noise), ("tas", e.tas_noise)):
        d = np.array([o[k] for o in out]) - s[k]
        assert np.std(d, axis=0) == pytest.approx(scale * np.array(sigma), rel=0.06)
        assert np.all(np.abs(np.mean(d, axis=0)) < 0.06 * scale * np.array(sigma))
    cos = [min(1.0, (np.trace(o["R"] @ s["R"].T) - 1) / 2) for o in out]
    angle = np.arccos(cos)
    assert math.degrees(np.sqrt(np.mean(angle**2))) == pytest.approx(scale * 0.3 * math.sqrt(3), rel=0.06)


def test_bias_wanders_slowly_with_the_right_spread():
    e = errors(pos_bias=(0.3, 0.3, 0.5), tas_scale=0.03)
    runs = np.array([[m.apply(truth())["p"] - truth()["p"] for _ in range(50)]
                     for m in (SensorModel(1.0, DT, seed, e) for seed in range(500))])
    assert np.std(runs[:, 0], axis=0) == pytest.approx(np.array(e.pos_bias), rel=0.15)  # from the start
    assert np.std(runs[:, -1], axis=0) == pytest.approx(np.array(e.pos_bias), rel=0.15)  # and does not grow
    assert np.all(np.std(runs[:, -1] - runs[:, 0], axis=0) < 0.3 * np.array(e.pos_bias))  # 1 s << tau_bias
    gain = [SensorModel(1.0, DT, seed, e).apply(truth())["tas"] / 40.0 for seed in range(500)]
    assert np.std(gain) == pytest.approx(0.03, rel=0.15)


@pytest.mark.parametrize("seed", [0, 1, 2])
def test_closed_loop_sustains_with_realistic_errors(seed):
    r = run(Scenario(W=10, T=35, noise=1.0, seed=seed))
    assert not r.crashed and [n for _, n, _ in r.transitions] == ["ENTRY", "LOOP"]
    assert r.n_loops >= 4
    assert r.peak_n < 7.0  # NMAX + 1, as for ideal sensors
    assert r.rms_path < 0.05
    e = [row["tas"] ** 2 / (2 * 9.80665) + row["h"] for row in r.rows]  # true energy, last vs second loop
    per = round((r.loops[-1]["t"] - r.loops[-2]["t"]) / DT)
    assert np.mean(e[-per:]) > np.mean(e[per:2 * per]) - 5.0
