"""Closed-loop scenarios: wind field + glider + the vehicle's Lua state machine.

These are the P2 acceptance tests: sustained energy-neutral loops in adequate wind, and safe, correct
exits for every abort path."""

import pytest

from dsoar.planner.sizing import operating_point
from dsoar.sim.closedloop import Scenario, run
from dsoar.sim.glider import GliderParams
from dsoar.sim.picasim import AIRCRAFT


def states(res):
    return [n for _, n, _ in res.transitions]


def reasons(res):
    return [r for _, _, r in res.transitions]


WX = {"WX_USE": 1}


@pytest.fixture(scope="module", params=[0, 1], ids=["no_station", "station"])
def nominal(request):
    return run(Scenario(W=10, T=45, params={"WX_USE": request.param}))


def test_sustained_loops(nominal):
    r = nominal
    assert not r.crashed
    assert states(r) == ["ENTRY", "LOOP"]  # never leaves LOOP
    assert r.n_loops >= 5
    assert r.rms_path < 0.05
    assert r.peak_n < 6.0 + 1.0  # NMAX + 1
    # energy at the same loop phase does not decay after the first loop
    e = [lp["e"] for lp in r.loops]
    assert e[-1] >= e[1] - 2.0


def test_matches_planner_airspeed(nominal):
    op = operating_point(10, 16, 20, 4, derate=0.8)  # NPLAN=4, DERATE=0.8 defaults
    v = [lp["v"] for lp in nominal.loops[1:]]
    assert sum(v) / len(v) == pytest.approx(op.v, rel=0.15)


def test_entry_from_slope():
    r = run(Scenario(W=10, T=25, start="slope"))
    assert not r.crashed and "LOOP" in states(r) and r.n_loops >= 2


def test_pilot_switch_override_is_immediate():
    r = run(Scenario(W=10, T=14, events=[(10.0, "sw", 0)]))
    t, name, why = r.transitions[-1]
    assert name == "STANDBY" and why == "switch" and t == pytest.approx(10.0, abs=0.03)


def test_stick_override():
    r = run(Scenario(W=10, T=12, events=[(8.0, "stick", True)]))
    assert r.transitions[-1][1:] == ("STANDBY", "stick")


def test_wind_drop_exits_safely():
    r = run(Scenario(W=10, T=45, params=WX, events=[(15.0, "W", 3.0)]))
    assert not r.crashed and "EXIT" in states(r) and states(r)[-1] == "STANDBY"
    assert r.min_clear > 5


def test_wind_drop_without_station_exits_safely():
    r = run(Scenario(W=10, T=45, events=[(15.0, "W", 3.0)]))
    assert not r.crashed and "EXIT" in states(r) and states(r)[-1] == "STANDBY"
    assert r.min_clear > 5


def test_stale_wind_exits():
    r = run(Scenario(W=10, T=35, params=WX, events=[(8.0, "wx_freeze", True)]))
    assert "EXIT" in states(r) and not r.crashed
    t_exit = next(t for t, n, _ in r.transitions if n == "EXIT")
    assert t_exit > 8.0 + 5  # not before WX_TMO


def test_too_little_wind_never_engages():
    r = run(Scenario(W=3, T=3, params=WX))
    assert states(r) == ["STANDBY"] and "wind low" in reasons(r)[0]


def test_terrain_margin_abort():
    r = run(Scenario(W=10, T=20, events=[(6.0, "P:HMARG", 45.0)]))
    assert "ABORT" in states(r) and not r.crashed
    assert states(r)[-1] in ("EXIT", "STANDBY")


def test_gps_loss_exits():
    r = run(Scenario(W=10, T=20, events=[(6.0, "gps_ok", False)]))
    t, _, why = r.transitions[2]  # EXIT, or straight to STANDBY if already high and level
    assert why == "gps" and t == pytest.approx(6.0, abs=0.03)
    assert not r.crashed


@pytest.mark.parametrize("plane", ["Ahi", "Phase6", "Spirit26", "ASW15"])
def test_other_airframes(plane):
    vc, ld, _ = AIRCRAFT[plane]
    r = run(Scenario(W=10, T=20, glider=GliderParams(vc=vc, ld=ld)))
    assert not r.crashed and states(r) == ["ENTRY", "LOOP"]
    assert r.n_loops >= 2 and r.rms_path < 0.08


def test_gusty_wind_no_crash():
    r = run(Scenario(W=10, T=40, gust_sigma=0.15, dir_sigma=10, seed=3))
    assert not r.crashed and r.n_loops >= 4
