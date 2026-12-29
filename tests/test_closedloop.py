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
from dsoar.sim.windfield import RidgeWind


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
    r = run(Scenario(W=10, T=45, params={**WX, "RIDGE": 0}, events=[(15.0, "W", 3.0)]))
    assert not r.crashed and "EXIT" in states(r) and states(r)[-1] == "STANDBY"
    assert r.min_clear > 5


def test_wind_drop_without_station_exits_safely():
    r = run(Scenario(W=10, T=48, events=[(15.0, "W", 3.0)]))
    assert not r.crashed and "EXIT" in states(r) and states(r)[-1] == "STANDBY"
    assert r.min_clear > 5


def test_stale_wind_exits():
    r = run(Scenario(W=10, T=35, params=WX, events=[(8.0, "wx_freeze", True)]))
    assert "EXIT" in states(r) and not r.crashed
    t_exit = next(t for t, n, _ in r.transitions if n == "EXIT")
    assert t_exit > 8.0 + 5  # not before WX_TMO


def test_too_little_wind_never_engages():
    r = run(Scenario(W=3, T=3, params={**WX, "RIDGE": 0}))
    assert states(r) == ["STANDBY"] and "wind low" in reasons(r)[0]


def test_terrain_margin_abort():
    r = run(Scenario(W=10, T=20, params={"RIDGE": 0}, events=[(6.0, "P:HMARG", 45.0)]))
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
    params = {"RIDGE": 0, "VMIN_X": 0.875 * vc, "DIRN": dirn, **how.get("params", {})}
    r = run(Scenario(W=W, T=42 if W == 14 else 34, noise=noise, seed=1, glider=GliderParams(vc=vc, ld=ld), **{**how, "params": params}))
    assert not r.crashed and states(r) == ["ENTRY", "LOOP", "EXIT", "STANDBY"]
    assert reasons(r)[-1] == ("pilot" if "events" in how else "max loops")
    ex, after = handover(r)
    h = after[0]
    path, roll = attitude(h)
    print(f"T={h['t'] - ex[0]['t']:.1f} s tas={h['tas']:.1f} ({h['tas'] / vc:.2f} VC) h={h['h']:.0f} s={h['s']:.0f} "
          f"path={path:.1f} roll={roll:.1f} min_clear={min(x['clear'] for x in ex):.0f}")
    assert 1.2 * vc < h["tas"] < max(1.6 * vc, h["wind"] + 7)  # faster in strong wind: not blown back over the crest
    assert abs(path) < 10 and abs(roll) < 10 and turn_rate(ex[-1], h) < 20
    assert h["h"] > 20 and h["s"] < 30
    assert h["t"] - ex[0]["t"] < 20.1
    assert min(x["clear"] for x in ex) > 15 and min(x["tas"] for x in ex) > vc
    assert max(x["h"] for x in ex) < 60 + 10
    after = [x for x in after if x["t"] < h["t"] + 5]
    assert after[-1]["t"] - h["t"] > 1.5
    assert all(0.9 * vc < x["tas"] < 2 * vc and x["clear"] > 15 and abs(attitude(x)[1]) < 15 for x in after)


def test_exit_outruns_strong_wind():
    # EXIT_V * VC is 16.5 m/s here: slower than the wind, it would hang behind the crest and sink into the lee
    r = run(Scenario(W=18, T=30, noise=1, seed=1, glider=GliderParams(vc=11.8, ld=20), params={"RIDGE": 0, "MAXLOOPS": 2}))
    ex, _ = handover(r)
    assert not r.crashed and states(r)[-1] == "STANDBY"
    assert all(x["tas"] > x["wind"] + 1 for x in ex if x["h"] > 0)


def test_exit_time_limit():
    r = run(Scenario(W=10, T=22, params={"RIDGE": 0, "EXIT_HMAX": 15, "EXIT_TMO": 6}, events=[(12.0, "sw", 1)]))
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
    ref = run(Scenario(W=10, T=45, params={"RIDGE": 0}, events=exit_again))
    r = run(Scenario(W=10, T=45, params={"RIDGE": 0}, events=[(8.0, *change), *exit_again]))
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
    r = run(Scenario(W=10, T=20 if why is None else 1, start="slope", params={"RIDGE": 0, "DIRN": 0}, **where))
    if why:
        assert states(r) == ["STANDBY"] and reasons(r) == ["not ready: " + why]
    else:
        assert not r.crashed and states(r) == ["ENTRY", "LOOP"]


def test_small_airframe_in_gusts():
    vc, ld, _ = AIRCRAFT["Ahi"]
    r = run(Scenario(W=10, T=30, gust_sigma=0.15, dir_sigma=10, seed=7, params={"VMIN_X": 0.875 * vc},
                     glider=GliderParams(vc=vc, ld=ld)))
    assert not r.crashed and r.n_loops >= 4


# --- ridge soaring and LAND ---------------------------------------------------------------------------------
MAIN_MID = (0.0, "sw", 1)
LAND_H = float(RidgeWind().terrain_h(-30.0)) + 15  # height rel. crest that LAND holds at the default landing point


def soar(W, T, events=(), plane=None, noise=0, gust=0.0, params=None, **kw):
    """Start on the windward side, near the crest, with the main switch at MID."""
    vc, ld, _ = AIRCRAFT[plane] if plane else (16, 20, 1)
    r = run(Scenario(W=W, T=T, start="slope", v0=1.4 * vc, noise=noise, gust_sigma=gust, dir_sigma=10 if gust else 0,
                     seed=2, glider=GliderParams(vc=vc, ld=ld), events=[MAIN_MID, *events],
                     params={"VMIN_X": 0.875 * vc, **(params or {})}, **kw))
    print(r.summary())
    return r, vc


@pytest.mark.parametrize("W, noise, gust, plane", [
    (8, 0, 0, None), (10, 1, 0.15, None), (14, 1, 0.15, None), (10, 1, 0.15, "Ahi")])
def test_ridge_soaring_is_sustained(W, noise, gust, plane):
    r, vc = soar(W, 180, plane=plane, noise=noise, gust=gust)
    assert not r.crashed and states(r) == ["RIDGE"]
    late = [x for x in r.rows if x["t"] > 60]
    assert min(x["h"] for x in late) > 4 and max(x["s"] for x in r.rows) < 0
    assert sum(x["h"] for x in late[-3000:]) > sum(x["h"] for x in late[:3000]) - 3 * 3000  # not sinking
    assert min(x["tas"] for x in r.rows) > 0.8 * vc and r.min_clear > 12
    assert max(abs(x["x"]) for x in r.rows) < 130  # wind from the west: the crest runs north


def test_ridge_height_is_limited():
    r, _ = soar(14, 120, params={"RDG_H": 10})
    assert states(r) == ["RIDGE"] and max(x["h"] for x in r.rows if x["t"] > 40) < 20


@pytest.mark.parametrize("W, dirn", [(10, 1), (10, -1), (14, 1)])
def test_ridge_to_loop_and_back(W, dirn):
    r, _ = soar(W, 130, [(37.0, "sw", 2), (100.0, "sw", 1)], noise=1, params={"DIRN": dirn})
    assert not r.crashed and [n for n in states(r) if n != "SEEK"] == ["RIDGE", "ENTRY", "LOOP", "EXIT", "RIDGE"]
    assert reasons(r)[-2:] == ["pilot", "pilot"] and r.n_loops >= 2


def test_loop_ended_by_itself_goes_on_soaring_until_switched_again():
    r, _ = soar(10, 160, [(1.0, "sw", 2), (100.0, "sw", 1), (102.0, "sw", 2)], params={"MAXLOOPS": 2})
    s = states(r)
    assert not r.crashed and s[:10] == ["RIDGE", *["SEEK", "ENTRY", "LOOP", "EXIT", "RIDGE"] * 2][:10]
    assert r.transitions[5][1:] == ("RIDGE", "max loops") and r.transitions[6][0] > 101.9


@pytest.mark.parametrize("events, why", [
    ([(60.0, "land", True), (75.0, "land", False)], "land switch"),
    ([(60.0, "sw", 1), (62.0, "sw", 2)], "pilot")])
def test_ds_resumes_while_the_switch_is_high(events, why):
    r, _ = soar(10, 140, [(0.0, "sw", 2), *events])
    s = states(r)
    i = reasons(r).index(why)
    assert not r.crashed and s[i] == "EXIT" and s[-3:] == ["SEEK", "ENTRY", "LOOP"]


def test_refusal_does_not_need_the_switch_cycled():
    r = run(Scenario(W=10, T=40, start="slope", v0=1.05 * 16, seed=2, params={"DIRN": 0}))
    assert reasons(r)[0] == "not ready: slow" and states(r)[1] == "SEEK" and not r.crashed


def test_held_stick_does_not_latch():
    r = run(Scenario(W=10, T=8, events=[(0.0, "stick", True), (2.0, "stick", False)]))
    assert states(r) == ["STANDBY", "ENTRY", "LOOP"] and r.transitions[1][0] == pytest.approx(2.0, abs=0.03)


def test_failed_entry_is_tried_again():
    r, _ = soar(10, 100, [(0.0, "sw", 2)], plane="Ahi", noise=1, gust=0.15)
    s = states(r)
    assert not r.crashed and s[:5] == ["SEEK", "ENTRY", "EXIT", "SEEK", "ENTRY"] and reasons(r)[2] == "slow"
    assert sum(x["state"] == 2 for x in r.rows) > 30 * 50


def test_gives_up_after_three_failed_entries_until_switched_again():
    r, _ = soar(10, 250, [(0.0, "sw", 2), (200.0, "sw", 1), (201.0, "sw", 2)], params={"CAPT_TMO": 0.5})
    i = states(r).index("RIDGE")
    assert not r.crashed and states(r)[:i] == ["SEEK", "ENTRY", "EXIT"] * 3
    assert reasons(r)[i] == "capture timeout, 3 tries" and r.transitions[i][0] < 200
    assert states(r)[i + 1] == "SEEK" and r.transitions[i + 1][0] == pytest.approx(201, abs=0.03)


def test_terrain_abort_is_not_tried_again():
    ref, _ = soar(10, 60, [(0.0, "sw", 2)])
    t = next(t for t, n, _ in ref.transitions if n == "ENTRY") + 0.5
    r, _ = soar(10, 100, [(0.0, "sw", 2), (t, "P:HMARG", 60), (t + 0.1, "P:HMARG", 6)])
    assert not r.crashed and states(r) == ["SEEK", "ENTRY", "ABORT", "EXIT", "RIDGE"] and reasons(r)[-1] == "terrain"


@pytest.mark.parametrize("event, why", [(("sw", 0), "switch"), (("stick", True), "stick"), (("mode_ok", False), "mode")])
def test_seek_follows_the_switch_and_releases_at_once(event, why):
    r, _ = soar(10, 8, [(2.0, "sw", 2), (4.0, "sw", 1), (5.0, "sw", 2), (6.0, *event)], start_hdg=0)
    assert states(r) == ["RIDGE", "SEEK", "RIDGE", "SEEK", "STANDBY"] and reasons(r)[-1] == why
    assert r.transitions[-1][0] == pytest.approx(6.0, abs=0.03)


@pytest.mark.parametrize("hdg, dirn", [(0, 1), (180, -1)])
def test_slow_entry_against_the_loop_is_refused_without_ridge_soaring(hdg, dirn):
    for d, want in ((dirn, ["STANDBY"]), (-dirn, ["ENTRY", "LOOP"])):
        r = run(Scenario(W=10, T=12, start="slope", start_hdg=hdg, v0=24, pos=(-20.0, 20.0), params={"RIDGE": 0, "DIRN": d}))
        assert not r.crashed and states(r) == want
        if want == ["STANDBY"]:
            assert reasons(r) == ["not ready: direction"]


def test_never_enters_slow_against_the_loop_direction():
    # flying the wrong way for DIRN 1 at this speed, a direct entry hits the hill
    r = run(Scenario(W=10, T=40, start="slope", v0=22.4))
    assert not r.crashed and states(r)[:3] == ["SEEK", "ENTRY", "LOOP"]


@pytest.mark.parametrize("W, noise, gust, plane, land_t", [
    (8, 1, 0.15, None, 60), (10, 1, 0.15, None, 60), (14, 0, 0, None, 60), (10, 0, 0, "Ahi", 60)])
def test_land_comes_down_and_holds(W, noise, gust, plane, land_t):
    r, vc = soar(W, land_t + 120, [(land_t, "land", True)], plane=plane, noise=noise, gust=gust)
    assert not r.crashed and states(r) == ["RIDGE", "LAND"]
    hold = [x for x in r.rows if x["t"] > land_t + 60]
    mean = sum(x["h"] for x in hold) / len(hold)
    print(f"hold {mean:.1f}, wanted {LAND_H:.1f}")
    assert mean < r.rows[int(land_t * 50)]["h"] - 5 and -5 < mean - LAND_H < 12
    assert min(x["tas"] for x in r.rows) > 0.8 * vc and r.min_clear > 12


@pytest.mark.parametrize("W", [8, 14])  # at 14 the exit ends far upwind
def test_land_from_loop_then_off(W):
    r = run(Scenario(W=W, T=150, noise=1, seed=1, events=[(12.0, "land", True), (100.0, "sw", 1), (130.0, "land", False)]))
    print(r.summary())
    assert not r.crashed and states(r) == ["ENTRY", "LOOP", "EXIT", "LAND", "RIDGE"]
    assert reasons(r)[2] == "land switch" and r.transitions[4][0] == pytest.approx(130, abs=0.03)
    assert all(abs(x["h"] - LAND_H) < 12 for x in r.rows if 100 < x["t"] < 130)


def test_land_without_landing_point_is_ignored():
    r, _ = soar(10, 30, [(10.0, "land", True)], land=None)
    assert states(r) == ["RIDGE"]


@pytest.mark.parametrize("land", [False, True])
@pytest.mark.parametrize("event, why", [(("sw", 0), "switch"), (("stick", True), "stick"), (("mode_ok", False), "mode")])
def test_soaring_override_is_immediate_and_latched(event, why, land):
    name, value = event
    back = [(20.0, name, 1 if name == "sw" else not value)] if name != "sw" else []
    r, _ = soar(10, 25, [(5.0, "land", land), (15.0, name, value), *back])
    t, n, reason = r.transitions[-1]
    assert (n, reason) == ("STANDBY", why) and t == pytest.approx(15.0, abs=0.03)


@pytest.mark.parametrize("land", [False, True])
@pytest.mark.parametrize("fault, why", [(("gps_ok", False), "gps"), (("overrun", True), "overrun")])
def test_soaring_health_fault_releases_level_and_upwind(fault, why, land):
    for t0 in (30.0, 34.0, 38.0):
        r, _ = soar(10, t0 + 12, [(15.0, "land", land), (t0, *fault)], noise=1)
        t, n, reason = r.transitions[-1]
        assert not r.crashed and (n, reason) == ("STANDBY", why) and t - t0 < 8.1
        x = next(x for x in r.rows if x["state"] == 0)
        assert abs(attitude(x)[1]) < 15 and x["ve"] < 5


@pytest.mark.parametrize("land", [False, True])
def test_soaring_without_lift_hands_over(land):
    r, _ = soar(10, 100, [(10.0, "land", land), (30.0, "W", 0.0)])
    x = next(x for x in r.rows if x["t"] > 30 and x["state"] == 0)
    assert states(r)[-1] == "STANDBY" and reasons(r)[-1] == "low" and x["clear"] > 15


def test_refusal_at_mid_does_not_block_high():
    r = run(Scenario(W=10, T=8, params={"RDG_S": 500}, events=[(0.0, "sw", 1), (0.5, "sw", 2)]))
    assert states(r) == ["STANDBY", "ENTRY", "LOOP"]
