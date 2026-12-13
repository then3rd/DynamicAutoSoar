import numpy as np
import pytest

from dsoar.sim.windfield import RidgeWind


def speed(wf, s, h):
    lu = wf.lee_unit()
    p = np.array([s * lu[0], s * lu[1], -h])
    return np.linalg.norm(wf.wind(p)[:2]), wf.wind(p)


def test_layer_profile_in_lee():
    wf = RidgeWind(W=10, dir_from=270, lee_az=90)
    zs, d = wf.layer(30.0)
    assert speed(wf, 30, zs + 3 * d)[0] == pytest.approx(10, rel=0.01)  # full wind above
    assert speed(wf, 30, zs - 3 * d)[0] < 2.0  # lee eddy below
    assert speed(wf, 30, float(zs))[0] == pytest.approx(5, abs=1.0)  # mid layer ~ W/2


def test_wind_blows_toward_lee():
    wf = RidgeWind(W=10, dir_from=270, lee_az=90)
    _, v = speed(wf, 20, 20)
    assert v[1] > 9.5 and abs(v[0]) < 1e-6  # west wind blows east


def test_windward_updraft():
    wf = RidgeWind(W=10)
    _, v = speed(wf, -40, float(wf.terrain_h(-40)) + 5)
    assert v[2] < -1.0  # NED: negative down = updraft


def test_terrain_and_vectorised():
    wf = RidgeWind()
    assert float(wf.terrain_h(0.0)) == 0.0
    assert float(wf.terrain_h(50)) < float(wf.terrain_h(-50)) < 0
    pts = np.zeros((5, 4, 3))
    assert wf.wind(pts).shape == (5, 4, 3)


def test_gusts_stationary_statistics():
    wf = RidgeWind(W=10, gust_sigma=0.15, seed=1)
    ws = []
    for _ in range(20000):
        wf.step(0.05)
        ws.append(wf.w_now)
    assert np.mean(ws) == pytest.approx(10, abs=0.5)
    assert np.std(ws) == pytest.approx(1.5, rel=0.25)
