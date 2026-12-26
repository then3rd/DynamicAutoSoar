"""dsoar-scenery: height map orientation, launch point, stored tuning, ranking of flights."""

import math
import re
import tomllib

import numpy as np
import pytest

from dsoar.sim import picasim as ps
from dsoar.tools import scenery as sc

KEYS = ["mTitle", "mInfo", "mObserverPosition.x", "mObserverPosition.y", "mObserverPosition.z", "mWindSpeed", "mWindBearing"]
BASE = ('<?xml version="1.0" ?>\n<EnvironmentSettings ' + " ".join(f'{k}="1"' for k in KEYS)
        + ' />\n<TerrainSettings mType="4" mPlainHeight="0" mTerrainSize="1" mPanoramaName="x" />\n')


def test_scenery_faces_the_right_way(tmp_path):
    """A straight ridge with its steep side to the north-east, read back the way PicaSim and the survey see it."""
    k = (np.arange(sc.NX) - sc.NX // 2) * sc.DX
    north, west = np.meshgrid(k, k, indexing="ij")
    s = (north - west) / math.sqrt(2)  # towards the north-east
    z = 2000 - np.where(s > 0, 0.6, 0.3) * np.abs(s)
    raw, pan, env = sc.scenery({"lat": 40.0, "lon": -112.0, "wind_from": 225.0, "launch": 30.0}, "Here", z, BASE)
    folder, envs = tmp_path / "SystemData/Panoramas/Here", tmp_path / "SystemSettings/Environment"
    folder.mkdir(parents=True)
    envs.mkdir(parents=True)
    (folder / "heightmap.raw").write_bytes(raw)
    (folder / "Panorama.xml").write_text(pan)
    (envs / "Here.xml").write_text(env)
    site = ps.load_site(tmp_path, "Here")
    assert site.dir_from == pytest.approx(225) and site.lee_az == pytest.approx(45, abs=2)
    assert np.hypot(*site.crest[:2]) < 5
    prof = dict(map(tuple, site.profile))
    assert prof[100.0] == pytest.approx(-60, abs=4) and prof[-100.0] == pytest.approx(-30, abs=4)
    x, y, h = (float(re.search(rf'mObserverPosition.{a}="([^"]*)', env)[1]) for a in "xyz")
    assert (x, -y) == pytest.approx((-21.2, -21.2), abs=0.1)  # north, east: upwind
    assert h == pytest.approx(2000 - 0.3 * 30 + 1.7 - z.min(), abs=1)
    env = sc.scenery({"lat": 40.0, "lon": -112.0, "wind_from": 225.0, "launch": 0.0, "side": 50.0}, "Here", z, BASE)[2]
    x, y = (float(re.search(rf'mObserverPosition.{a}="([^"]*)', env)[1]) for a in "xy")
    assert (x, -y) == pytest.approx((-35.4, 35.4), abs=0.1)  # south-east: left when facing the south-west wind


def test_with_params_keeps_the_rest():
    text = "lat = 1.0  # pin\n\n[params]\nRIDGE = 1\nTILT = 30  # note\n"
    new = sc.with_params(text, {"TILT": 25.0, "ZOFS": -1.5})
    assert new == "lat = 1.0  # pin\n\n[params]\nRIDGE = 1\nTILT = 25  # note\nZOFS = -1.5\n"
    assert tomllib.loads(new)["params"] == {"RIDGE": 1, "TILT": 25, "ZOFS": -1.5}


def test_rank_puts_crashes_last():
    def r(crashed, ds):
        return {"crashed": crashed, "ds": ds, "loops": 1, "fps": 60}

    best = sc.rank([({"A": 1}, [r(True, 90), r(False, 90)]), ({"A": 2}, [r(False, 20), r(False, 30)]),
                    ({"A": 3}, [r(False, 40), r(False, 50)])])
    assert [v["A"] for v, _ in best] == [3, 2, 1]


def test_stored_sites_load():
    for f in sc.SITES.glob("*.toml"):
        site = sc.load(f.stem)
        assert {"lat", "lon", "wind_from", "launch", "h_engage", "params"} <= site.keys()
