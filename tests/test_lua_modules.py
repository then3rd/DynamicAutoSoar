"""Unit tests of the vehicle's pure-Lua modules (run under Lua 5.3 via lupa) against Python references."""

import math

import numpy as np
import pytest

from dsoar.planner.sizing import operating_point, radius_for
from dsoar.sim.glider import quat_from_dcm, quat_from_euler, quat_to_dcm
from dsoar.sim.luahost import LuaHost


@pytest.fixture(scope="module")
def host():
    return LuaHost()


def xyz(t):
    return np.array([t.x, t.y, t.z])


def test_quaternion_rotation_matches_numpy(host):
    g3 = host.require("ds/geom")
    for roll, pitch, yaw in [(0.3, -0.2, 1.0), (1.4, 0.5, -2.5), (-2.0, 0.1, 3.0)]:
        q = quat_from_euler(roll, pitch, yaw)
        R = quat_to_dcm(q)
        v = np.array([0.3, -1.2, 2.0])
        assert np.allclose(xyz(g3.q_rotate(host.quat(q), host.vec(v))), R @ v)
        assert np.allclose(xyz(g3.q_rotate_inv(host.quat(q), host.vec(v))), R.T @ v)
        lq = g3.q_from_euler(roll, pitch, yaw)
        assert np.allclose([lq.w, lq.x, lq.y, lq.z], q)


def test_loop_geometry(host):
    gd = host.require("ds/guidance")
    L = gd.loop(host.vec([10, 20, -5]), 90.0, 30.0, 40.0, 1)  # wind blowing east
    top = xyz(gd.point(L, math.pi / 2))
    bot = xyz(gd.point(L, 3 * math.pi / 2))
    assert top[1] < 20 < bot[1]  # top is upwind (west), bottom downwind (east)
    assert -top[2] > 5 > -bot[2]  # top is high
    assert -top[2] == pytest.approx(5 + 40 * math.sin(math.radians(30)))
    # projection of points on the loop: zero error and correct phase
    for th in np.linspace(0.1, 6.2, 7):
        p = gd.point(L, th)
        pr = gd.project(L, p, host.vec([0, 0, 0]))
        assert pr.th == pytest.approx(th)
        assert abs(pr.e_r) < 1e-9 and abs(pr.e_n) < 1e-9
    # tangent at th=0 points upwind and up (climbing upwind crossing)
    pr = gd.project(L, gd.point(L, 0.0), host.vec([0, 0, 0]))
    assert pr.that.y < 0 and pr.that.z < 0


@pytest.mark.parametrize("az", [0, 90, 200, 315])
@pytest.mark.parametrize("dirn", [1, -1])
def test_direction_is_clockwise_from_above(host, az, dirn):
    gd = host.require("ds/guidance")
    L = gd.loop(host.vec([0, 0, 0]), az, 30.0, 40.0, dirn)
    p = [xyz(gd.point(L, th)) for th in np.linspace(0, 2 * math.pi, 25)]
    bearing = np.unwrap([math.atan2(x[1], x[0]) for x in p])  # from north to east: clockwise
    assert bearing[-1] - bearing[0] == pytest.approx(2 * math.pi * dirn)


def test_v_expected_matches_python_planner(host):
    plan = host.require("ds/plan")
    for W in (6, 10, 15):
        op = operating_point(W, 16, 20, 4, derate=0.8)
        assert plan.v_expected(W, 16, 20, 4, 0.8) == pytest.approx(op.v, rel=1e-3)


def test_plan_radius_matches_python(host):
    gd = host.require("ds/guidance")
    for v in (20, 40, 60):
        assert gd.plan_radius(v, 16, 4, 10, 200) == pytest.approx(radius_for(v, 16, 4, 10, 200))


def test_loop_azimuth_clamped_to_crest_normal(host):
    plan = host.require("ds/plan")
    assert plan.loop_azimuth(270, 90, 30)[0] == pytest.approx(90)
    assert plan.loop_azimuth(300, 90, 30)[0] == pytest.approx(120)
    assert plan.loop_azimuth(330, 90, 30)[0] == pytest.approx(120)  # 150 clamped to +30
    assert plan.loop_azimuth(200, 90, 30)[0] == pytest.approx(60)  # 20 -> -70 clamped to -30


def test_site_interpolation(host):
    Site = host.require("ds/site")
    t = host.table({"lee_az": 90, "profile": [[-20, -10], [0, 0], [20, -30]]})
    s = Site.new(t, host.vec([0, 0, 0]))
    assert s.terrain_h(s, 10) == pytest.approx(-15)
    assert s.terrain_h(s, 40) == pytest.approx(-60)  # extrapolated
    clr, sd, h = s.clearance(s, host.vec([0, 10, -5]))  # 10 m east (downwind) and 5 m up
    assert (sd, h, clr) == pytest.approx((10, 5, 20))


def test_plan_keeps_loop_clear_of_terrain(host):
    plan, Site, Fsm = host.require("ds/plan"), host.require("ds/site"), host.require("ds/fsm")
    s = Site.new(host.table({"lee_az": 90, "profile": [[-50, -30], [0, 0], [30, -5], [200, -10]]}),
                 host.vec([0, 0, 0]))
    P = Fsm.new(host.table({}), s).P
    L = plan.make(P, s, 270, 45, None, 0)
    assert L.min_clear >= P.HMARG - 1e-6
    assert L.raised > 0


def test_rates_level_flight_is_zero(host):
    gd = host.require("ds/guidance")
    q = host.quat([1, 0, 0, 0])
    fl = gd.lift_for_accel(host.vec([0, 0, 0]), host.vec([1, 0, 0]))
    p, qr, r, _, along = gd.rates_for_lift(
        fl, host.table({"q": q, "tas": 20, "f_body": host.vec([0, 0, -9.80665])}),
        host.table({"roll_tc": 0.1, "kn": 8, "nmax": 6, "lift_min": 0.3}))
    assert (p, qr, r) == pytest.approx((0, 0, 0), abs=1e-9)
    assert along == pytest.approx(9.80665)


def test_no_wind_plan_uses_crest_normal(host):
    plan, Site, Fsm = host.require("ds/plan"), host.require("ds/site"), host.require("ds/fsm")
    s = Site.new(host.table({"lee_az": 70, "profile": [[-50, -30], [0, 0], [200, -200]]}), host.vec([0, 0, 0]))
    assert plan.make(Fsm.new(host.table({}), s).P, s, None, 35, None, 0).az == pytest.approx(70)


def test_roll_fades_out_at_low_lift(host):
    gd = host.require("ds/guidance")
    s = host.table({"q": host.quat([1, 0, 0, 0]), "tas": 30, "f_body": host.vec([0, 0, -9.8])})
    k = host.table({"roll_tc": 0.25, "kn": 3, "nmax": 6, "lift_min": 0.3})
    p = [gd.rates_for_lift(host.vec([0, g * 9.80665, 0]), s, k)[0] for g in (0.2, 0.6, 1.0, 3.0)]
    full = math.pi / 2 / 0.25
    assert p == pytest.approx([0, full / 2, full, full])


def test_rates_roll_toward_lift(host):
    gd = host.require("ds/guidance")
    q = host.quat([1, 0, 0, 0])  # level, heading north
    # want to turn right (east): lift has +y (east) component
    fl = host.vec([0, 3 * 9.8, -9.8])
    p, *_ = gd.rates_for_lift(fl, host.table({"q": q, "tas": 30, "f_body": host.vec([0, 0, -9.8])}),
                              host.table({"roll_tc": 0.1, "kn": 8, "nmax": 6, "lift_min": 0.3}))
    assert p > 0  # roll right


def test_eases_off_just_before_known_gust(host):
    gd, Fsm = host.require("ds/guidance"), host.require("ds/fsm")
    site = host.require("ds/site").new(host.table({"name": "t", "lee_az": 90, "profile": [[-200, -60], [0, 0], [200, -60]]}),
                                       host.vec([0, 0, 0]))
    fsm = Fsm.new(host.table({}), site)
    fsm.L = gd.loop(host.vec([0, 60, -30]), 90, 30, 40, 1)
    pr = gd.project(fsm.L, gd.point(fsm.L, 4.0), host.vec([0, 0, 0]))
    v = 30 * xyz(pr.that)
    x = v / 30
    z = xyz(pr.rhat)  # wings level with the turn: lift towards the loop centre
    q = quat_from_dcm(np.column_stack([x, np.cross(z, x), z]))

    def ncmd(gust_th):
        fsm.state, fsm.t_state = Fsm.LOOP, 0
        fsm.gust = host.table({"th": gust_th, "dn": 7.0})
        out = fsm.update(fsm, host.table({
            "t": 0.1, "p": gd.point(fsm.L, 4.0), "v": host.vec(v), "q": host.quat(q), "f_body": host.vec([0, 0, -20]),
            "tas": 30, "sw": 2, "stick": False, "ekf_ok": True, "gps_ok": True, "rc_ok": True, "mode_ok": True,
            "fence_ok": True, "overrun": False}))
        assert int(out.state) == Fsm.LOOP
        return out.log.ncmd

    assert ncmd(4.1) < 0.6  # 0.13 s ahead
    assert ncmd(5.0) > 1.5 and ncmd(3.5) > 1.5  # far ahead, already passed


def test_plan_widens_after_g_peaks_and_recovers(host):
    Fsm = host.require("ds/fsm")
    site = host.require("ds/site").new(host.table({"name": "t", "lee_az": 90, "profile": [[-200, -60], [200, -60]]}),
                                       host.vec([0, 0, 0]))
    fsm = Fsm.new(host.table({}), site)  # NMAX 6, NPLAN 4
    s = host.table({"tas": 50})
    fsm.replan(fsm, s, 1, None)
    fsm.v_loop = 50

    def after(npk):
        fsm.e_hist = host.table([50, 45])
        fsm.last_loop = host.table({"npk": npk})
        fsm.replan(fsm, s, 1, None, fsm.L)
        return fsm.nplan, fsm.L.R, len(fsm.e_hist)

    r0 = fsm.L.R
    n1, r1, hist = after(10)
    assert n1 == 3.5 and r1 > r0 and hist == 0  # the energy trend starts over
    assert after(10)[0] == 3 and after(10)[::2] == (3, 2)  # never below 3; no more history resets there
    assert after(6.5)[0] == 3  # deadband
    assert [after(5)[0] for _ in range(5)] == [3.25, 3.5, 3.75, 4, 4]


def lee_state(host, tas, wind=16.0, up=0.0, **kw):
    """Level flight 40 m behind the crest and 20 m above it, heading upwind (west) into this wind."""
    s = {"t": 0.0, "p": host.vec([0, 40, -20]), "v": host.vec([0, wind - tas, -up]), "q": host.quat(quat_from_euler(0, 0, -math.pi / 2)),
         "f_body": host.vec([0, 0, -9.81]), "tas": tas, "sw": 2, "land": False, "stick": False, "overrun": False,
         **{k: True for k in ("ekf_ok", "gps_ok", "rc_ok", "mode_ok", "fence_ok")}, **kw}
    return host.table(s)


@pytest.fixture
def fsm(host):
    prof = [[float(s), -0.5 * abs(s)] for s in range(-200, 301, 10)]
    site = host.require("ds/site").new(host.table({"name": "t", "lee_az": 90.0, "profile": prof}), host.vec([0, 0, 0]))
    f = host.require("ds/fsm").new(host.table({"VC": 11.8, "VMIN_X": 14}), site)
    f.L = host.table({"xw": host.vec([0, 1, 0]), "n": host.vec([0, 0, -1])})
    return f


def test_headwind_is_remembered_below_the_layer(host, fsm):
    fsm.track_wind(fsm, lee_state(host, 20.0))
    assert fsm.head == pytest.approx(16)
    for i in range(1, 101):  # 2 s in the calm air
        fsm.track_wind(fsm, lee_state(host, 20.0, wind=0.0, t=i * 0.02))
    assert fsm.head > 14


def test_loop_is_left_before_it_hangs_in_the_wind(host, fsm):
    fsm.head = 16
    assert fsm.hanging(fsm, lee_state(host, 21.0), 20)
    assert not fsm.hanging(fsm, lee_state(host, 25.0), 20)
    assert not fsm.hanging(fsm, lee_state(host, 21.0), -10)  # below the layer: slow is normal there


def test_exit_dives_for_speed_behind_the_crest_only(host, fsm):
    fsm.head = 16
    s = lee_state(host, 18.0)
    lee, _, _, _ = fsm.slow_down(fsm, s, 20, 40, 40, 60)
    out, _, _, _ = fsm.slow_down(fsm, s, 20, -40, 40, 60)
    assert lee.z > 0 and out.z == pytest.approx(0, abs=0.5)  # z is down


@pytest.mark.parametrize("tas, most", [(12.0, 1.5), (40.0, 6.0)])
def test_abort_pulls_no_harder_than_the_airspeed_allows(host, fsm, tas, most):
    fsm.state = fsm.ABORT
    seen = {}
    fsm.fly_accel = lambda f, s, a, nlim: seen.update(n=nlim, a=xyz(a)) or (0, 0, 0, 0, 0)
    fsm.L = host.require("ds/plan").make(fsm.P, fsm.site, None, 30.0, None, 0)
    fsm.update(fsm, lee_state(host, tas, wind=2 * tas, up=2.0))
    assert seen["n"] == pytest.approx(most, abs=0.05)
    assert seen["a"][1] < 0  # carried downwind: turns into the wind too
