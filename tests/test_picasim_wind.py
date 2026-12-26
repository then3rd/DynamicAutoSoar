"""The wind added to PicaSim (tools/picasim/dsoar_wind.h), compiled on its own."""

import ctypes
import math
import shutil
import subprocess
from pathlib import Path

import numpy as np
import pytest

HEADER = Path(__file__).resolve().parents[1] / "tools/picasim"
SHIM = """
#include "dsoar_wind.h"
extern "C" {
float speed(float attached, float outer, float lee, float z, float depth, float fetch) {
    return dsoar::layerSpeed(attached, outer, lee, z, dsoar::layerAt(depth, fetch, 2.0f, 0.12f)); }
float eddy(const float* l, int n, int i, float gradient, float fetch) {
    return dsoar::eddyAmplitude(l, n, i, gradient, dsoar::layerAt(100, fetch, 2.0f, 0.12f)); }
float gain(float u, float strength) { return dsoar::crestGain(u, strength); }
float curvature(float d2, float slope) { return dsoar::sheetCurvature(d2, slope); }
// Gaussian ridge of height h and half-width l at half height, at distance x from its crest
void hill(float h, float l, float x, float z, float* out) {
    auto f = dsoar::hillFlow([=](float r) { float q = (x + r) / l; return h * std::exp(-0.6931472f * q * q); }, z);
    out[0] = f.u; out[1] = f.w; }
}
"""


@pytest.fixture(scope="module")
def lib(tmp_path_factory):
    if not shutil.which("g++"):
        pytest.skip("needs g++")
    d = tmp_path_factory.mktemp("wind")
    (d / "shim.cpp").write_text(SHIM)
    subprocess.run(["g++", "-std=c++17", "-Wall", "-Werror", "-O1", "-shared", "-fPIC", f"-I{HEADER}", d / "shim.cpp",
                    "-o", d / "wind.so"], check=True)
    so = ctypes.CDLL(str(d / "wind.so"))
    f = ctypes.c_float
    for name, args in {"speed": [f] * 6, "eddy": [ctypes.POINTER(f), ctypes.c_int, ctypes.c_int, f, f], "gain": [f, f],
                       "curvature": [f, f]}.items():
        getattr(so, name).argtypes, getattr(so, name).restype = args, f
    so.hill.argtypes = [f] * 4 + [ctypes.POINTER(f)]
    return so


def hill(lib, h, l, x, z):
    out = (ctypes.c_float * 2)()
    lib.hill(h, l, x, z, out)
    return np.array(out[:])


def test_layer_profile(lib):
    for fetch in (20, 80):
        d = 2 + 0.12 * fetch
        z = np.linspace(-40, 40, 4001)
        u = np.array([lib.speed(9, 12, -2, x, 100, fetch) for x in z])
        assert u[0] == pytest.approx(-2, abs=0.01) and u[-1] == pytest.approx(12, abs=0.01)
        assert np.interp(0, z, u) == pytest.approx(5, abs=0.01)  # halfway
        assert np.gradient(u, z).max() == pytest.approx(14 / d, rel=0.01)  # vorticity thickness
        width = np.interp(-2 + 0.9 * 14, u, z) - np.interp(-2 + 0.1 * 14, u, z)
        assert width == pytest.approx(math.atanh(0.8) * d, rel=0.01)


def test_no_jump_where_the_flow_separates(lib):
    assert lib.speed(9, 12, -2, 1, 0, 50) == 9  # no depth
    assert lib.speed(9, 12, -2, 1, 5, 0) == 9  # a hollow, not a lee
    u = [lib.speed(9, 12, 0, 0.5 - 0.3 * x, 0.3 * x, x) for x in np.arange(0, 30, 0.05)]  # along a slope falling away
    assert np.abs(np.diff(u)).max() < 0.2


def test_eddies(lib):
    waves = (ctypes.c_float * 6)(16, 32, 64, 128, 256, 512)
    for fetch in (0.01 + 4, 40, 120):
        d = 2 + 0.12 * fetch
        a = np.array([lib.eddy(waves, 6, i, 10 / d, fetch) for i in range(6)])
        assert math.sqrt((a**2 / 4).sum()) == pytest.approx(1.5, rel=0.01)  # 0.15 of the 10 m/s across the layer
        assert a[np.array(waves) > 20 * max(d, 4)].max(initial=0) < 0.5 * a.max()
    assert lib.eddy(waves, 6, 0, 0, 40) == 0  # outside the layer


def test_crest_speed_up(lib):
    h, l = 20, 100
    assert hill(lib, 0, l, 0, 5) == pytest.approx([0, 0])
    top = hill(lib, h, l, 0, 0)
    assert top[0] == pytest.approx(2 * math.sqrt(math.log(2) / math.pi) * h / l, rel=0.1)  # exact for z -> 0
    assert hill(lib, h, l, -250, 0)[0] < -0.02  # slower at the foot
    u = [hill(lib, h, l, 0, z)[0] for z in (3, 30, 100, 300)]
    assert np.all(np.diff(u) < 0) and u[2] < 0.5 * u[0]
    x = -60.0  # lift at the surface is the slope
    slope = -2 * math.log(2) * x / l**2 * h * math.exp(-math.log(2) * (x / l) ** 2)
    assert hill(lib, h, l, x, 0.01)[1] == pytest.approx(slope, rel=0.03)
    assert abs(top[1]) < 1e-3


@pytest.mark.parametrize("x", [-150, -60, 0, 80])
def test_flow_is_divergence_free(lib, x):
    e, z = 5.0, 30.0
    du = (hill(lib, 20, 100, x + e, z)[0] - hill(lib, 20, 100, x - e, z)[0]) / (2 * e)
    dw = (hill(lib, 20, 100, x, z + e)[1] - hill(lib, 20, 100, x, z - e)[1]) / (2 * e)
    assert du + dw == pytest.approx(0, abs=2e-4)  # the terms themselves reach 2e-3


def test_limits(lib):
    assert lib.gain(5, 1) == pytest.approx(1.8) and lib.gain(-5, 1) == pytest.approx(0.6)
    assert lib.gain(0.3, 0) == 1
    assert lib.curvature(0.007, -0.3) == pytest.approx(0.007) and lib.curvature(0.007, 0.6) == pytest.approx(0.047)
