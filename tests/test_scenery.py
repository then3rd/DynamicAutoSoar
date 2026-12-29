"""dsoar-scenery: height map orientation, launch point, stored tuning, ranking of flights, areas, walks, the map page."""

import base64
import json
import math
import re
import threading
import tomllib
import urllib.error
import urllib.request

import numpy as np
import pytest

from dsoar.sim import picasim as ps
from dsoar.tools import pick, walk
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


# --- areas and walks ---
SITE = {"lat": 40.0, "lon": -112.0, "wind_from": 225.0, "launch": 30.0}


def hill(site):
    """Ground on the site's grid, the same place on Earth for every area: a ridge through the pin, steep to the north-east."""
    _, _, half, dx = sc.grid(site)
    k = np.arange(sc.NX) * dx - half
    north, west = np.meshgrid(k, k, indexing="ij")
    x, y = sc.pin(site)
    s = ((north - x) - (west - y)) / math.sqrt(2)
    return 2000 - np.where(s > 0, 0.6, 0.3) * np.abs(s)


def track(site, north, west, alt):
    lat, lon, *_ = sc.grid(site)
    kn, ke = walk.offset(lat, lon, lat + 1e-3, lon + 1e-3)
    return np.stack([lat + north / kn * 1e-3, lon - west / ke * 1e-3, alt], axis=1)


@pytest.mark.parametrize("size", [1000, 2048, 4000])
def test_area_off_centre(tmp_path, size):
    site = SITE | {"area": {"lat": 40.0008, "lon": -111.9995, "size": size}}
    sc.check(site)
    raw, pan, env = sc.scenery(site, "Here", hill(site), BASE)
    for f, data in {"SystemData/Panoramas/Here/heightmap.raw": raw, "SystemData/Panoramas/Here/Panorama.xml": pan.encode(),
                    "SystemSettings/Environment/Here.xml": env.encode()}.items():
        sc.write(tmp_path / f, data)
    s = ps.load_site(tmp_path, "Here")
    assert s.lee_az == pytest.approx(45, abs=2)
    assert np.hypot(s.crest[0] + 88.8, s.crest[1] + 42.7) < 5  # the pin: 0.0008 deg south, 0.0005 deg west of the centre
    x, y = (float(re.search(rf'mObserverPosition.{a}="([^"]*)', env)[1]) for a in "xy")
    assert (x, -y) == pytest.approx((-88.8 - 21.2, -42.7 - 21.2), abs=0.2)


def test_area_limits():
    for area in ({"lat": 40.0, "lon": -112.0, "size": 900}, {"lat": 40.002, "lon": -112.0, "size": 1000}):
        with pytest.raises(SystemExit, match="area"):
            sc.check(SITE | {"area": area})


def test_with_head_keeps_comments():
    text = "# lat = old\nlat = 1.0  # pin\nlaunch = 2.0\nwalk = \"A\"\n\n[params]\nRIDGE = 1  # lat = 5\n"
    area = {"lat": 1.5, "lon": 2.0, "size": 1000}
    new = sc.with_head(text, {"lat": 1.25, "walk": None, "area": area})
    assert new == ("# lat = old\nlat = 1.25  # pin\nlaunch = 2.0\narea = {lat = 1.5, lon = 2.0, size = 1000}\n\n"
                   "[params]\nRIDGE = 1  # lat = 5\n")
    assert tomllib.loads(sc.with_head(new, {"area": area | {"size": 2000}, "walk": "B"})) == {
        "lat": 1.25, "launch": 2.0, "walk": "B", "area": area | {"size": 2000}, "params": {"RIDGE": 1}}


def test_walk_corrects_the_ground_near_the_track():
    site = SITE | {"area": {"lat": 40.0, "lon": -112.0, "size": 1000}}
    lat, lon, half, dx = sc.grid(site)
    z = hill(site)
    n, w = (a.ravel() for a in np.meshgrid(np.arange(-60, 61, 4.0), np.arange(-60, 61, 4.0)))
    bump = 3 * np.exp(-(n**2 + w**2) / 200)
    alt = ps._bilinear(z, dx, np.stack([n, w], axis=1)) + bump
    tracks = [track(site, n, w, alt - 17.0), track(site, n, w, alt + 4.0)]  # two zero levels
    d = walk.blend(z, dx, lat, lon, tracks) - z

    def at(north, west):
        return d[round((north + half) / dx), round((west + half) / dx)]

    assert at(0, 0) == pytest.approx(3, abs=0.3) and at(8, 0) == pytest.approx(3 * math.exp(-64 / 200), abs=0.3)
    assert abs(at(40, 40)) < 0.05
    assert at(80, 0) == 0 and at(0, -300) == 0
    assert "offset -17.0" in walk.report(z, dx, lat, lon, tracks[0])
    with pytest.raises(SystemExit, match="no points"):
        walk.blend(z, dx, lat + 1, lon, tracks)


def test_walk_fades_out():
    site = SITE | {"area": {"lat": 40.0, "lon": -112.0, "size": 1000}}
    lat, lon, half, dx = sc.grid(site)
    n = np.arange(-100, 101, 1.0)
    d = walk.blend(np.zeros((sc.NX, sc.NX)), dx, lat, lon, [track(site, n, 0 * n, np.where(n > 0, 2.0, 0.0) + np.where(n < -50, -2.0, 0.0))])
    row = d[round((60 + half) / dx), round(half / dx):]
    assert row[0] == pytest.approx(2, abs=0.05) and (np.diff(row) <= 1e-9).all() and row[math.ceil(16 / dx)] == 0


def test_walk_readers(tmp_path):
    gpx = tmp_path / "a.gpx"
    gpx.write_text('<gpx xmlns="http://www.topografix.com/GPX/1/1"><trk><trkseg>'
                   '<trkpt lat="40" lon="-112"><ele>1500.5</ele><fix>3d</fix></trkpt>'
                   '<trkpt lat="40" lon="-112"><ele>1</ele><fix>2d</fix></trkpt>'
                   '<trkpt lat="40" lon="-112"><ele>1</ele><hdop>9</hdop></trkpt><trkpt lat="40" lon="-112"/></trkseg></trk></gpx>')
    pts, bad = walk.read(gpx)
    assert pts.tolist() == [[40, -112, 1500.5]] and bad == 3
    f = tmp_path / "a.csv"
    f.write_text("lat,lon,alt,acc\n40,-112,1500.5,0.02\n40,-112,1500.5,12\n")
    assert walk.read(f)[1] == 1
    f.write_text("x,y\n1,2\n")
    with pytest.raises(SystemExit, match="columns"):
        walk.read(f)
    gps = {"mavpackettype": "GPS", "I": 0, "Status": 6, "Spd": 1.0, "Lat": 40.0, "Lng": -112.0, "Alt": 1500.5}
    gpa = {"mavpackettype": "GPA", "I": 0, "HAcc": 0.02, "VAcc": 0.03}
    pts, bad = walk.from_messages([gpa, gps, gps | {"I": 1}, gps | {"Status": 2}, gps | {"Spd": 20.0}, gpa | {"VAcc": 9.0}, gps])
    assert pts == [(40.0, -112.0, 1500.5)] and bad == 3


@pytest.fixture
def places(tmp_path, monkeypatch):
    monkeypatch.setattr(sc, "ROOT", tmp_path)
    monkeypatch.setattr(sc, "SITES", tmp_path / "sites")
    monkeypatch.setattr(sc, "DATA", tmp_path / "data")
    monkeypatch.setattr(sc, "ground", lambda site, name: hill(site))
    return tmp_path / "sites"


def test_import_walk_adds_tracks_once(places, tmp_path, capsys):
    f = tmp_path / "a.csv"
    f.write_text("lat,lon,alt\n40,-112,1501.8\n40.0001,-112,1502.8\n")
    sc.import_walk("New", f, 1.8)
    assert "track 1, 2 points" in capsys.readouterr().out
    with pytest.raises(SystemExit, match="already"):
        sc.import_walk("New", f, 1.8)
    f.write_text("lat,lon,alt\n40,-112,1511.8\n")
    sc.import_walk("New", f, 1.8)
    a, b = walk.load(places / "walks/New.csv")
    assert a[:, 2] == pytest.approx([1500, 1501]) and b[:, 2] == pytest.approx([1510])


def test_pick_previews_and_saves(places):
    sc.write(places / "Old.toml", b"lat = 40.0  # pin\nlon = -112.0\nwind_from = 225.0\nlaunch = 30.0\nh_engage = 9.0\n\n[params]\nTILT = 33\n")
    sc.write(places / "Other.toml", b"")
    s = pick.server("Old")
    threading.Thread(target=s.serve_forever, daemon=True).start()
    url = f"http://127.0.0.1:{s.server_port}/"
    try:
        page = urllib.request.urlopen(url).read().decode()
        first = json.loads(re.search(r"const S = (\{.*\}), \$ =", page)[1])
        q = {k: first[k] for k in ("area", "pin", "launch", "size", "wind_from", "walk", "name")}

        def post(what, **kw):
            r = urllib.request.Request(url + what, json.dumps(q | kw).encode(), {"X-Token": first["token"]})
            return json.load(urllib.request.urlopen(r))

        r = post("preview")
        assert "lee azimuth 45" in r["text"] and "warning" not in r["text"] and "walk" not in r
        assert base64.b64decode(r["shade"]).startswith(b"\x89PNG")
        assert "saved" in post("save", size=1500)["text"]
        site = sc.load("Old")
        assert site["area"]["size"] == 1500 and site["params"] == {"TILT": 33} and site["h_engage"] == 9
        assert (site["launch"], site["side"]) == pytest.approx((30, 0), abs=0.1)
        assert "exists" in post("save", name="Other")["error"] and "name" in post("save", name="../x")["error"]
        assert "edge" in post("save", size=1000, area=[40.003, -112.0])["error"]
        assert "saved" in post("save", name="New")["text"] and sc.load("New")["params"] == {"RIDGE": 1}
        with pytest.raises(urllib.error.HTTPError):
            urllib.request.urlopen(urllib.request.Request(url + "save", b"{}"))
    finally:
        s.shutdown()
        s.server_close()
