"""Summary figure and animated replay render without error (needs the viz extra)."""

import pytest

matplotlib = pytest.importorskip("matplotlib")
matplotlib.use("Agg")

from dsoar.sim import viz
from dsoar.sim.closedloop import Scenario, ridge_wind, run


@pytest.fixture(scope="module")
def short():
    sc = Scenario(W=10, T=8)
    return run(sc), ridge_wind(sc)


def test_plot(short, tmp_path):
    res, wf = short
    out = tmp_path / "a.png"
    viz.plot(res, wf, out, nmax=6)
    assert out.stat().st_size > 10_000


def test_animate_gif(short, tmp_path):
    res, wf = short
    out = tmp_path / "a.gif"
    viz.animate(res, wf, out, fps=5, speed=4.0)
    assert out.stat().st_size > 0
