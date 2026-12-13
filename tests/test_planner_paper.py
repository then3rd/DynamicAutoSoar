"""Planner equations vs Richardson (2012) Tables 1 & 2 and text (unballasted Vc=45 mph, ballasted 55 mph,
(L/D)max = 31.4). Paper values are rounded; tolerances reflect that."""

import math

import pytest

from dsoar.planner import rayleigh as r
from dsoar.planner.polar import Polar
from dsoar.planner.sizing import operating_point, radius_for

M, FT, LD = r.MPH, r.FT, 31.4

# Table 1: V mph -> (t_opt Vc45, t_opt Vc55, n Vc45, n Vc55, Wmin mph)
TABLE1 = {
    200: (2.9, 4.3, 20, 13, 20),
    300: (1.9, 2.9, 44, 30, 30),
    400: (1.5, 2.2, 79, 53, 40),
    500: (1.2, 1.7, 123, 83, 50),
    600: (1.0, 1.4, 178, 119, 60),
}


@pytest.mark.parametrize("V", TABLE1)
def test_table1(V):
    t45, t55, n45, n55, wmin = TABLE1[V]
    for vc, t_ref, n_ref, d_ref in ((45, t45, n45, 270), (55, t55, n55, 400)):
        t = r.t_opt(V * M, vc * M)
        assert t == pytest.approx(t_ref, abs=0.051)
        assert r.load_factor(V * M, t) == pytest.approx(n_ref, abs=0.6)
        assert r.diameter(V * M, t) / FT == pytest.approx(d_ref, abs=5)
        assert r.delta_v(V * M, t, vc * M, LD) / M == pytest.approx(wmin, abs=0.5)
        assert r.w_min(V * M, LD) / M == pytest.approx(wmin, abs=0.5)
    assert r.d_opt(45 * M) / FT == pytest.approx(270, abs=2)


# Table 2: (V mph, t s) -> (d ft, Wmin Vc45, Wmin Vc55, V/W Vc45, V/W Vc55, n)
# Two Wmin cells in the paper disagree with Eq. 4 *and* with the paper's own V/W row; the
# recomputed values (marked) are asserted. See docs/paper-notes.md.
TABLE2 = {
    (500, 1.0): (230, 51, 58, 9.9, 8.7, 143),
    (500, 1.5): (350, 52, 51, 9.6, 9.9, 95),
    (500, 2.0): (470, 58, 50.5, 8.7, 9.9, 72),  # paper prints 53 for Vc55
    (500, 2.5): (580, 66, 53, 7.6, 9.4, 57),
    (500, 3.0): (700, 74.4, 58, 6.7, 8.6, 48),  # paper prints 78 for Vc45
    (600, 2.0): (560, 77, 63, 7.8, 9.5, 86),
    (600, 3.0): (840, 103, 77, 5.8, 7.8, 57),
}


@pytest.mark.parametrize("key", TABLE2)
def test_table2(key):
    V, t = key
    d, w45, w55, vw45, vw55, n = TABLE2[key]
    assert r.diameter(V * M, t) / FT == pytest.approx(d, rel=0.015)
    assert r.load_factor(V * M, t) == pytest.approx(n, abs=0.6)
    for vc, w_ref, vw_ref in ((45, w45, vw45), (55, w55, vw55)):
        w = r.delta_v(V * M, t, vc * M, LD) / M
        assert w == pytest.approx(w_ref, abs=0.6)
        assert V / w == pytest.approx(vw_ref, abs=0.11)


def test_vmax_ten_times_wind():
    # Eq. 8, and the exact root of Eq. 4 at t_opt is close to it for fast flight
    assert r.v_max_fast(50, LD) == pytest.approx(500, abs=1)
    assert r.v_max(50 * M, 45 * M, LD) / M == pytest.approx(500, rel=0.01)


def test_fixed_period_vmax_text_discrepancy():
    # Text: W=50 mph, t=3 s -> "370 mph (520 ft)" unballasted, "450 mph (630 ft)" ballasted.
    # Eq. 4 gives ~395/453 mph; ballasted agrees, unballasted is ~7% higher (documented).
    v45 = r.v_max(50 * M, 45 * M, LD, t=3.0) / M
    v55 = r.v_max(50 * M, 55 * M, LD, t=3.0) / M
    assert v45 == pytest.approx(395, abs=3)
    assert v55 == pytest.approx(450, rel=0.02)
    assert r.diameter(v55 * M, 3.0) / FT == pytest.approx(630, rel=0.02)


def test_t_opt_fast_approx():
    assert r.t_opt_fast(500 * M, 45 * M) == pytest.approx(r.t_opt(500 * M, 45 * M), rel=0.01)


def test_delta_v_minimised_at_t_opt():
    V, vc = 60.0, 16.0
    t0 = r.t_opt(V, vc)
    w0 = r.delta_v(V, t0, vc, 20)
    assert r.delta_v(V, t0 * 1.05, vc, 20) > w0 < r.delta_v(V, t0 * 0.95, vc, 20)


def test_polar_roundtrip():
    p = Polar.from_vc_ld(mass=2.0, area=0.35, vc=16.0, ld=20.0)
    assert p.vc == pytest.approx(16.0)
    assert p.ld_max == pytest.approx(20.0)
    assert p.cd(p.cl_star) * 20 == pytest.approx(p.cl_star)


def test_operating_point_respects_g_limit():
    op = operating_point(10.0, vc=16.0, ld=20.0, n_max=12.0, derate=1.0)
    assert op.load <= 12.0 + 1e-6
    assert op.limited_by == "g-limit"
    assert r.delta_v(op.v, op.t, 16.0, 20.0) == pytest.approx(10.0, rel=1e-4)
    assert op.radius == pytest.approx(radius_for(op.v, 16.0, 12.0), rel=1e-6)
    # derate lowers achievable speed
    assert operating_point(10.0, 16.0, 20.0, 12.0, derate=0.8).v < op.v


def test_operating_point_too_little_wind():
    with pytest.raises(ValueError):
        operating_point(1.0, vc=16.0, ld=20.0, n_max=12.0)


def test_radius_formula_matches_period():
    V, n = 50.0, 8.0
    t = r.t_for_load(V, n)
    assert radius_for(V, 10.0, n) == pytest.approx(V * t / (2 * math.pi))
