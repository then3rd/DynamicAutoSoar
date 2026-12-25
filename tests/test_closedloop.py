"""Closed-loop scenarios: wind field + glider + the vehicle's Lua state machine.

These are the P2 acceptance tests: sustained energy-neutral loops in adequate wind, and safe, correct
exits for every abort path."""

import math
from itertools import pairwise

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


def handover(r):
    """Rows from the start of EXIT and from the handover to the base mode on."""
    i = next(k for k, x in enumerate(r.rows) if x["state"] == 3)
    j = next(k for k in range(i, len(r.rows)) if r.rows[k]["state"] == 0)
    return r.rows[i:j], r.rows[j:]


def attitude(x):
    """True flight path and roll angles, deg."""
    roll = math.atan2(2 * (x["q1"] * x["q2"] + x["q3"] * x["q4"]), 1 - 2 * (x["q2"] ** 2 + x["q3"] ** 2))
    return math.degrees(math.asin(-x["vd"] / x["tas"])), math.degrees(roll)


def turn_rate(a, b):
    """Mean body rate between two rows, deg/s."""
    dot = abs(sum(a[k] * b[k] for k in ("q1", "q2", "q3", "q4")))
    return math.degrees(2 * math.acos(min(dot, 1))) / (b["t"] - a["t"])


MID, LOOPS2 = {"events": [(13.0, "sw", 1)]}, {"params": {"MAXLOOPS": 2}}


@pytest.mark.parametrize("W, dirn, noise, how, plane", [
    (8, 1, 0, LOOPS2, None),
    (10, -1, 1, LOOPS2, None),
    (14, 1, 1, LOOPS2, None),  # most excess speed: reaches EXIT_HMAX still fast
    (8, -1, 1, MID, None),
    (10, 1, 0, MID, None),
    (10, -1, 0, {"events": [(16.0, "sw", 1)]}, None),  # on the downwind half: finishes the loop first
    (14, -1, 1, MID, None),
    (12, 1, 1, {**MID, "gust_sigma": 0.15, "dir_sigma": 10}, None),
    (10, 1, 1, LOOPS2, "Ahi"),
    (12, -1, 1, MID, "Ahi"),
])
def test_exit_hands_over_in_steady_flight(W, dirn, noise, how, plane):
    vc, ld, _ = AIRCRAFT[plane] if plane else (16, 20, 1)
    params = {"VMIN_X": 0.875 * vc, "DIRN": dirn, **how.get("params", {})}
    r = run(Scenario(W=W, T=42 if W == 14 else 34, noise=noise, seed=1, glider=GliderParams(vc=vc, ld=ld), **{**how, "params": params}))
    assert not r.crashed and states(r) == ["ENTRY", "LOOP", "EXIT", "STANDBY"]
    assert reasons(r)[-1] == ("pilot" if "events" in how else "max loops")
    ex, after = handover(r)
    h = after[0]
    path, roll = attitude(h)
    print(f"T={h['t'] - ex[0]['t']:.1f} s tas={h['tas']:.1f} ({h['tas'] / vc:.2f} VC) h={h['h']:.0f} s={h['s']:.0f} "
          f"path={path:.1f} roll={roll:.1f} min_clear={min(x['clear'] for x in ex):.0f}")
    assert 1.2 < h["tas"] / vc < 1.6
    assert abs(path) < 10 and abs(roll) < 10 and turn_rate(ex[-1], h) < 20
    assert h["h"] > 20 and h["s"] < 30
    assert h["t"] - ex[0]["t"] < 20.1
    assert min(x["clear"] for x in ex) > 15 and min(x["tas"] for x in ex) > vc
    assert max(x["h"] for x in ex) < 60 + 10
    after = [x for x in after if x["t"] < h["t"] + 5]
    assert after[-1]["t"] - h["t"] > 1.5
    assert all(0.9 * vc < x["tas"] < 2 * vc and x["clear"] > 15 and abs(attitude(x)[1]) < 15 for x in after)


def test_exit_time_limit():
    r = run(Scenario(W=10, T=22, params={"EXIT_HMAX": 15, "EXIT_TMO": 6}, events=[(12.0, "sw", 1)]))
    ex, after = handover(r)
    path, roll = attitude(after[0])
    assert after[0]["t"] - ex[0]["t"] == pytest.approx(6, abs=0.1) and not r.crashed
    assert after[0]["tas"] > 1.6 * 16 and abs(path) < 12 and abs(roll) < 10  # still fast, but level


@pytest.mark.parametrize("event, why", [(("sw", 0), "switch"), (("stick", True), "stick"), (("mode_ok", False), "mode")])
def test_override_during_exit_is_immediate(event, why):
    r = run(Scenario(W=10, T=15, events=[(12.0, "sw", 1), (13.0, *event)]))
    assert r.transitions[-2][1:] == ("EXIT", "pilot")
    t, name, reason = r.transitions[-1]
    assert (name, reason) == ("STANDBY", why) and t == pytest.approx(13.0, abs=0.03)


def test_health_exit_stays_short():
    ts = []
    for events in ([(12.0, "overrun", True), (12.02, "overrun", False)],  # one late cycle is enough
                   [(12.0, "sw", 1), (12.5, "gps_ok", False)]):  # fails while slowing down
        r = run(Scenario(W=10, T=18, events=events))
        assert not r.crashed and states(r)[-2:] == ["EXIT", "STANDBY"]
        ts.append(r.transitions[-1][0])
    assert max(ts) < 12 + 4


def turns(r, t0=0.0):
    """True heading change in LOOP from time t0 on, in turns: positive is clockwise seen from above."""
    yaw = [math.atan2(2 * (x["q1"] * x["q4"] + x["q2"] * x["q3"]), 1 - 2 * (x["q3"] ** 2 + x["q4"] ** 2))
           for x in r.rows if x["state"] == 2 and x["t"] >= t0]
    return sum(math.remainder(b - a, 2 * math.pi) for a, b in pairwise(yaw)) / (2 * math.pi)


@pytest.mark.parametrize("dirn", [1, -1])
@pytest.mark.parametrize("dir_from, lee_az, noise", [(270, 90, 0), (30, 220, 1)])
def test_direction_seen_from_above(dirn, dir_from, lee_az, noise):
    r = run(Scenario(W=10, T=25, dir_from=dir_from, lee_az=lee_az, noise=noise, params={"DIRN": dirn}))
    print(r.summary(), turns(r))
    assert not r.crashed and states(r) == ["ENTRY", "LOOP"] and r.rms_path < 0.05
    assert turns(r) * dirn > 2.5


@pytest.mark.parametrize("hdg, want", [(0, -1), (180, 1)])
@pytest.mark.parametrize("noise", [0, 1])
def test_auto_direction_follows_the_approach(hdg, want, noise):
    r = run(Scenario(W=10, T=25, start="slope", start_hdg=hdg, noise=noise, params={"DIRN": 0}))
    print(r.summary(), turns(r))
    assert not r.crashed and states(r) == ["ENTRY", "LOOP"] and r.n_loops >= 2 and r.rms_path < 0.05
    assert turns(r) * want > 2


@pytest.mark.parametrize("change", [("P:DIRN", -1), ("P:DIRN", 0), ("dirn", -1)])
def test_direction_change_waits_for_next_engagement(change):
    # Exit, then engage again right after the handover: from further upwind (over 90 m) ENTRY gets too slow,
    # with or without a direction change
    exit_again = [(13.0, "sw", 1), (20.0, "sw", 2)]
    ref = run(Scenario(W=10, T=45, events=exit_again))
    r = run(Scenario(W=10, T=45, events=[(8.0, *change), *exit_again]))
    print(r.summary(), turns(r, 20.0))
    assert not r.crashed and states(r) == ["ENTRY", "LOOP", "EXIT", "STANDBY", "ENTRY", "LOOP"]
    assert [x["y"] for x in r.rows if x["t"] < 20] == [x["y"] for x in ref.rows if x["t"] < 20]
    assert turns(ref, 20.0) > 1
    if change[1] == -1:
        assert turns(r, 20.0) < -1


def test_direction_change_in_loop_is_ignored():
    ref, r = (run(Scenario(W=10, T=45, events=e)) for e in ([], [(15.0, "P:DIRN", -1)]))
    assert r.rms_path == ref.rms_path < 0.02 and r.n_loops == ref.n_loops


@pytest.mark.parametrize("fault", [("gps_ok", False), ("ekf_ok", False), ("overrun", True)])
@pytest.mark.parametrize("W, t0", [(14, 16.2), (14, 18.3), (10, 14.8), (10, 16.2)])  # these used to hit the hill
def test_health_exit_is_level_and_clear_of_the_hill(fault, W, t0):
    r = run(Scenario(W=W, T=t0 + 16, noise=1, seed=3, events=[(t0, *fault)]))
    ex, after = handover(r)
    path, roll = attitude(after[0])
    assert not r.crashed and after[0]["t"] - ex[0]["t"] < 8.1
    assert abs(path) < 12 and abs(roll) < 15 and after[0]["ve"] < 0  # level, upwind (wind from the west)


@pytest.mark.parametrize("where, why", [
    ({"v0": 24, "pos": (-150, 40)}, "far"),
    ({"v0": 24, "pos": (-60, 20), "start_hdg": 90}, "far"),  # has to turn round first
    ({"v0": 30, "pos": (-150, 40)}, None),
    ({"v0": 47, "pos": (-25, 125)}, "high"),
    ({"v0": 30, "pos": (-25, 60)}, None),
])
def test_engages_only_from_within_reach(where, why):
    r = run(Scenario(W=10, T=20 if why is None else 1, start="slope", params={"DIRN": 0}, **where))
    if why:
        assert states(r) == ["STANDBY"] and reasons(r) == ["not ready: " + why]
    else:
        assert not r.crashed and states(r) == ["ENTRY", "LOOP"]


def test_small_airframe_in_gusts():
    vc, ld, _ = AIRCRAFT["Ahi"]
    r = run(Scenario(W=10, T=30, gust_sigma=0.15, dir_sigma=10, seed=7, params={"VMIN_X": 0.875 * vc},
                     glider=GliderParams(vc=vc, ld=ld)))
    assert not r.crashed and r.n_loops >= 4
