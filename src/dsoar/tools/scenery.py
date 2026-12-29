"""dsoar-scenery: real places (USA) as PicaSim sceneries, each with its own tuning, in sites/<name>.toml.

    dsoar-scenery add MyRidge 40.3274 -111.9793 --wind-from 225   # pin on the crest; fetches USGS elevation
    dsoar-scenery walk MyRidge track.gpx --height 1.8             # ground walked with a GPS: GPX, CSV or ArduPilot .bin
    dsoar-scenery pick MyRidge                                    # choose area, pin, launch point and wind on a map
    dsoar-scenery list
    dsoar-scenery tune MyRidge RDG_S=10,20,30 ZOFS=1,3 --save     # headless flights, best values into the file
    SCENERY=MyRidge just picasim 11 --rc                          # fly it: installs it and uses its tuning

A site file has lat, lon (the pin), wind_from (deg true), launch (m upwind of the pin: where you stand and launch),
optionally side (m to the left of the pin facing the wind), h_engage (height above the crest at which the test pilot
asks for DS), area (lat, lon of the centre and size in m of the square to simulate; default 2048 m around the pin), walk
(name of the walk in sites/walks/ to correct the ground with) and [params], DS params as in docs/params.md without the DS_ prefix.
Needs gdalwarp, and unshare and ip for `tune`.
"""

from __future__ import annotations

import argparse
import csv
import itertools
import math
import os
import re
import subprocess
import sys
import tempfile
import tomllib
import urllib.parse
import urllib.request
from concurrent.futures import ThreadPoolExecutor
from pathlib import Path
from queue import SimpleQueue

import numpy as np

from dsoar.sim.picasim import Site, load_site
from dsoar.tools import walk

ROOT = Path(__file__).resolve().parents[3]
SITES = ROOT / "sites"
DATA = ROOT / "external/picasim/squashfs-root/usr/share/picasim/data"
BASE = "MountainsDynamicSoaring3D"  # everything but place and wind comes from this stock scenery
DEP = "https://elevation.nationalmap.gov/arcgis/rest/services/3DEPElevation/ImageServer/exportImage"
NX, DX = 1025, 2.0  # PicaSim needs 2^k + 1 points; DX is the default spacing
SIZES = 1000, 4000  # m, side of the area
MARGIN = 400  # m from the pin to the edge of the area: the survey looks 360 m downwind
WIND = "11"


def load(name: str) -> dict:
    path = SITES / f"{name}.toml"
    if not path.exists():
        raise SystemExit(f"no {path}; known: {', '.join(sorted(p.stem for p in SITES.glob('*.toml'))) or 'none'}")
    return tomllib.loads(path.read_text())


def grid(site: dict) -> tuple[float, float, float, float]:
    """Centre lat, lon, half the side and the spacing of the simulated square."""
    a = site.get("area", {"lat": site["lat"], "lon": site["lon"], "size": (NX - 1) * DX})
    return a["lat"], a["lon"], a["size"] / 2, a["size"] / (NX - 1)


def pin(site: dict) -> tuple[float, float]:
    """The pin in PicaSim axes (north, west), m from the centre."""
    n, e = walk.offset(*grid(site)[:2], site["lat"], site["lon"])
    return float(n), -float(e)


def launch_point(site: dict) -> tuple[float, float]:
    (x, y), a = pin(site), math.radians(site["wind_from"])
    up, side = site["launch"], site.get("side", 0.0)
    return x + up * math.cos(a) + side * math.sin(a), y + side * math.cos(a) - up * math.sin(a)


def check(site: dict) -> None:
    half = grid(site)[2]
    if not SIZES[0] <= 2 * half <= SIZES[1]:
        raise SystemExit(f"area: size must be {SIZES[0]} to {SIZES[1]} m")
    if max(map(abs, pin(site))) > half - MARGIN:
        raise SystemExit(f"area: the pin must be at least {MARGIN} m from the edge")
    if max(map(abs, launch_point(site))) >= half:
        raise SystemExit("area: the launch point is outside")


def with_head(text: str, values: dict) -> str:
    """The site file's text with these values before [params]. None removes a key. Comments stay."""
    head, _, tail = text.partition("[params]\n")
    for k, v in values.items():
        old = rf'(?m)^({k}[ \t]*=[ \t]*)(?:\{{[^}}\n]*\}}|"[^"\n]*"|[^\s#]+)'
        if v is None:
            head = re.sub(old + r".*\n", "", head)
            continue
        new = "{" + ", ".join(f"{a} = {b}" for a, b in v.items()) + "}" if isinstance(v, dict) else f'"{v}"' if isinstance(v, str) else str(v)
        head, n = re.subn(old, lambda m, new=new: m[1] + new, head)
        if not n:
            head = f"{head.rstrip()}\n{k} = {new}\n\n"
    return f"{head}[params]\n{tail}"


def with_params(text: str, params: dict) -> str:
    """The site file's text with these values in [params], which is its last section. The rest stays as it is."""
    head, _, tail = text.partition("[params]\n")
    for k, v in params.items():
        tail, n = re.subn(rf"(?m)^({k}\s*=\s*)[^\s#]+", rf"\g<1>{v:g}", tail)
        if not n:
            tail += f"{k} = {v:g}\n"
    return f"{head}[params]\n{tail}"


def write(path: Path, data: bytes) -> None:
    """Replace a file at once, and only if it changes: another PicaSim may be reading it."""
    if not path.exists() or path.read_bytes() != data:
        path.parent.mkdir(parents=True, exist_ok=True)
        tmp = path.with_name(f"{path.name}.{os.getpid()}")
        tmp.write_bytes(data)
        tmp.replace(path)


def fetch(site: dict, dem: Path) -> None:
    """Best elevation USGS has there (1 m lidar where flown), in web mercator."""
    r = 6378137.0
    lat, lon, half, dx = grid(site)
    k = 1 / math.cos(math.radians(lat))
    x, y = r * math.radians(lon), r * math.asinh(math.tan(math.radians(lat)))
    h = (half + 50) * k
    n = round(2 * h / k / max(1.0, dx / 2))
    q = {"bbox": f"{x - h},{y - h},{x + h},{y + h}", "bboxSR": 3857, "imageSR": 3857, "size": f"{n},{n}", "format": "tiff",
         "pixelType": "F32", "interpolation": "RSP_BilinearInterpolation", "f": "image"}
    with urllib.request.urlopen(f"{DEP}?{urllib.parse.urlencode(q)}", timeout=180) as f:
        data = f.read()
    if data[:2] not in (b"II", b"MM"):
        raise SystemExit(f"USGS sent no elevation: {data[:300]!r}")
    write(dem, data)


def heights(site: dict, dem: Path) -> np.ndarray:
    """AMSL heights z[north, west] around the centre of the area."""
    lat, lon, half, dx = grid(site)
    h = half + dx / 2
    with tempfile.TemporaryDirectory() as t:
        subprocess.run(["gdalwarp", "-q", "-t_srs", f"+proj=aeqd +lat_0={lat} +lon_0={lon} +units=m",
                        "-te", *map(str, (-h, -h, h, h)), "-tr", str(dx), str(dx), "-r", "bilinear", "-ot", "Float32",
                        "-dstnodata", "-99999", "-of", "ENVI", dem, f"{t}/z"], check=True, timeout=300)
        z = np.fromfile(f"{t}/z", "<f4").reshape(NX, NX)  # rows north to south, columns west to east
    if not np.isfinite(z).all() or z.min() < -500 or z.min() == z.max():
        raise SystemExit(f"no complete elevation data there (USA only): see {dem}")
    return z[::-1, ::-1]


def ground(site: dict, name: str) -> np.ndarray:
    """USGS heights of the site's area, downloaded once per area. Without the walk."""
    a = site.get("area")
    dem = ROOT / "external/terrain" / (f"areas/{a['lat']}_{a['lon']}_{a['size']}.tif" if a else f"{name}/dem.tif")
    if not dem.exists():
        print(f"{name}: fetching elevation from USGS")
        fetch(site, dem)
    return heights(site, dem)


def walked(site: dict, z: np.ndarray) -> np.ndarray:
    lat, lon, _, dx = grid(site)
    return walk.blend(z, dx, lat, lon, walk.load(SITES / f"walks/{site['walk']}.csv")) if site.get("walk") else z


def scenery(site: dict, name: str, z: np.ndarray, base: str) -> tuple[bytes, str, str]:
    """PicaSim's height map, Panorama.xml and environment. PicaSim axes here: x north, y west, z above the lowest point."""
    z = z - z.min()
    hi, (_, _, half, dx) = float(z.max()), grid(site)
    (px, py), (x, y) = pin(site), launch_point(site)
    eye = float(z[round((x + half) / dx), round((y + half) / dx)]) + 1.7
    folder = f"SystemData/Panoramas/{name}"
    pan = (f'<?xml version="1.0" ?>\n<Panorama heightmapFile="{folder}/heightmap.raw" nx="{NX}" dx="{dx}" minZ="0" '
           f'maxZ="{hi:.3f}" pinX="{px:.3f}" pinY="{py:.3f}" windBearing="{-site["wind_from"]}" plainHeight="0"/>\n')
    for k, v in {"mTitle": name, "mInfo": f"{site['lat']}, {site['lon']} (USGS elevation{', corrected by a walk' if site.get('walk') else ''})",
                 "mObserverPosition.x": f"{x:.3f}", "mObserverPosition.y": f"{y:.3f}",
                 "mObserverPosition.z": f"{eye:.3f}", "mWindBearing": -site["wind_from"], "mPlainHeight": 0,
                 "mTerrainSize": 2 * half, "mPanoramaName": folder}.items():
        base, n = re.subn(rf'(\s{re.escape(k)}=")[^"]*"', rf'\g<1>{v}"', base)
        assert n == 1, k
    return np.round(z.T / hi * 65535).astype("<u2").tobytes(), pan, base  # x runs fastest in the file


def install(name: str) -> None:
    site, envs = load(name), DATA / "SystemSettings/Environment"
    if not envs.exists():
        raise SystemExit("PicaSim is not unpacked yet: run `just picasim` once")
    check(site)
    raw, pan, env = scenery(site, name, walked(site, ground(site, name)), (envs / f"{BASE}.xml").read_text())
    folder = DATA / "SystemData/Panoramas" / name
    write(folder / "heightmap.raw", raw)
    write(folder / "Panorama.xml", pan.encode())
    write(envs / f"{name}.xml", env.encode())


def check_name(name: str) -> None:
    """For a new site."""
    if not re.fullmatch(r"[A-Za-z0-9_-]+", name) or name.startswith("dsoar"):
        raise SystemExit("name: letters, digits, - and _ only, and not dsoar...")
    if (SITES / f"{name}.toml").exists() or (DATA / "SystemSettings/Environment" / f"{name}.xml").exists():
        raise SystemExit(f"{name} exists already")


def new_text(lat: float, lon: float, wind_from: float, launch: float) -> str:
    return (f"lat = {lat}  # pin, on the crest\nlon = {lon}\nwind_from = {wind_from}  # deg true\n"
            f"launch = {launch}  # m upwind of the pin\nh_engage = 20.0  # m above the crest: the test pilot asks for DS\n\n"
            "[params]\nRIDGE = 1\n")


def crest_report(site: dict, s: Site) -> str:
    x, y = pin(site)
    off = float(np.hypot(s.crest[0] - x, s.crest[1] + y))
    text = f"crest {off:.0f} m from the pin, lee azimuth {s.lee_az:.0f} deg"
    if off > 40 or abs((s.lee_az - site["wind_from"]) % 360 - 180) > 30:
        text += "\nwarning: the pin is not close to a crest that faces this wind; check both"
    return text


def import_walk(name: str, file: Path, height: float) -> None:
    if not re.fullmatch(r"[A-Za-z0-9_-]+", name):
        raise SystemExit("name: letters, digits, - and _ only")
    track, bad = walk.read(file)
    track[:, 2] -= height
    path = SITES / f"walks/{name}.csv"
    tracks = walk.load(path) if path.exists() else []
    if any(t.shape == track.shape and np.allclose(t, track, rtol=0, atol=(1e-7, 1e-7, 1e-2)) for t in tracks):
        raise SystemExit(f"{file} is in {path} already")
    write(path, walk.dump([*tracks, track]))
    print(f"{path.relative_to(ROOT)}: track {len(tracks) + 1}, {len(track)} points, {bad} dropped")
    known = (SITES / f"{name}.toml").exists()
    lat, lon = (float(x) for x in np.median(track[:, :2], axis=0).round(6))
    site = load(name) if known else {"lat": lat, "lon": lon, "area": {"lat": lat, "lon": lon, "size": 2000}}
    g = grid(site)
    print(walk.report(ground(site, name), g[3], g[0], g[1], track))
    if site.get("walk") != name:
        print(f"not used yet: tick the walk in `just scenery pick {name}` and save")


def add(name: str, lat: float, lon: float, wind_from: float, launch: float) -> None:
    path = SITES / f"{name}.toml"
    check_name(name)
    text = new_text(lat, lon, wind_from, launch)
    write(path, text.encode())
    try:
        install(name)
    except BaseException:
        path.unlink()
        raise
    print(f"{path.relative_to(ROOT)}: {crest_report(load(name), load_site(DATA, name))}")


def fly(name: str, values: dict, W: str, T: float, slot: int) -> dict:
    """One headless flight in its own network namespace, so port 7777 is free and flights can run side by side."""
    out = ROOT / f"out/tune{slot}.csv"
    out.unlink(missing_ok=True)
    cmd = ["unshare", "-rn", "--pid", "--fork", "--kill-child", "--mount-proc", "sh", "-c", 'ip link set lo up; exec "$@"', "sh",
           "tools/run_picasim.sh", "--T", str(T), "--csv", str(out), "--set", *(f"{k}={v:g}" for k, v in values.items())]
    p = subprocess.run(cmd, check=False, cwd=ROOT, stdin=subprocess.DEVNULL, capture_output=True, text=True, timeout=T + 300,  # loading takes up to 120 s
                       env={**os.environ, "SCENERY": name, "W": W, "HEADLESS": "1", "RUN": f"-tune{slot}",
                            "XVFB_NUM": str(200 + 10 * slot), "LP_NUM_THREADS": "3", "UV_OFFLINE": "1"})
    m = re.search(r"^loops=(\d+) crashed=(\w+)", p.stdout, re.MULTILINE)
    if p.returncode or not m or not out.exists():
        raise SystemExit(f"flight failed:\n{(p.stdout + p.stderr)[-1500:]}")
    with open(out, newline="") as f:
        rows = list(csv.DictReader(f))
    t = np.array([float(r["t"]) for r in rows])
    on = np.array([r["state"] == "2" for r in rows])
    return {"loops": int(m[1]), "crashed": m[2] == "True", "ds": float(np.diff(t)[on[1:]].sum()), "fps": len(t) / t[-1]}


def rank(results: list[tuple[dict, list[dict]]]) -> list[tuple[dict, dict]]:
    """Best first: fewest crashes, then the longest time in the loop."""
    table = [(v, {"crashes": sum(r["crashed"] for r in rs), "ds": float(np.mean([r["ds"] for r in rs])),
                  "loops": float(np.mean([r["loops"] for r in rs])), "fps": min(r["fps"] for r in rs)}) for v, rs in results]
    return sorted(table, key=lambda x: (x[1]["crashes"], -x[1]["ds"]))


def tune(name: str, grid: list[str], winds: list[str], T: float, repeat: int, jobs: int, save: bool) -> None:
    load(name)
    install(name)
    keys = [g.split("=")[0].upper() for g in grid]
    combos = [dict(zip(keys, v)) for v in itertools.product(*([float(x) for x in g.split("=")[1].split(",")] for g in grid))]
    slots: SimpleQueue = SimpleQueue()
    for i in range(jobs):
        slots.put(i)

    def one(job):
        values, W = job
        slot = slots.get()
        try:
            r = fly(name, values, W, T, slot)
        finally:
            slots.put(slot)
        print(f"  W={W} {values}: {r['loops']} loops, {r['ds']:.0f} s in DS{', crashed' if r['crashed'] else ''}", flush=True)
        return r

    todo = [(c, W) for c in combos for W in winds for _ in range(repeat)]
    print(f"{len(todo)} flights of up to {T:.0f} s, {jobs} at a time")
    with ThreadPoolExecutor(jobs) as pool:
        flown = list(pool.map(one, todo))
    n = len(winds) * repeat
    best = rank([(c, flown[i * n:(i + 1) * n]) for i, c in enumerate(combos)])
    for v, r in best:
        print(f"{r['crashes']}/{n} crashed, {r['ds']:5.1f} s in DS, {r['loops']:4.1f} loops, {r['fps']:.0f} fps: "
              + " ".join(f"{k}={x:g}" for k, x in v.items()))
    if save and best[0][0]:
        path = SITES / f"{name}.toml"
        write(path, with_params(path.read_text(), best[0][0]).encode())
        print(f"saved to {path.relative_to(ROOT)}")


def main(argv=None):
    ap = argparse.ArgumentParser(description=__doc__, formatter_class=argparse.RawDescriptionHelpFormatter)
    sub = ap.add_subparsers(dest="cmd", required=True)
    p = sub.add_parser("add", help="store a new place")
    p.add_argument("name")
    p.add_argument("lat", type=float)
    p.add_argument("lon", type=float)
    p.add_argument("--wind-from", type=float, required=True, help="deg true")
    p.add_argument("--launch", type=float, default=30.0, help="launch point, m upwind of the pin (default: %(default)s)")
    p = sub.add_parser("walk", help="import ground walked with a GPS")
    p.add_argument("name")
    p.add_argument("file", type=Path, help=".gpx, .csv (lat,lon,alt) or ArduPilot .bin")
    p.add_argument("--height", type=float, default=0.0, help="GPS antenna above the ground, m (default: %(default)s)")
    p = sub.add_parser("pick", help="choose the area, pin, launch point and wind on a map in the browser")
    p.add_argument("name", nargs="?", default="")
    p = sub.add_parser("install", help="(re)build the PicaSim files; run_picasim.sh does this by itself")
    p.add_argument("name")
    sub.add_parser("list", help="stored places")
    p = sub.add_parser("tune", help="try DS params in headless flights")
    p.add_argument("name")
    p.add_argument("grid", nargs="*", help="KEY=value,value,... (none: fly the stored tuning)")
    p.add_argument("--W", default=WIND, help="wind speeds, m/s, comma-separated (default: %(default)s)")
    p.add_argument("--T", type=float, default=120.0, help="flight time, s")
    p.add_argument("--repeat", type=int, default=1, help="flights per value and wind; they come out much alike, so rather give more winds")
    p.add_argument("--jobs", type=int, default=max(1, (os.cpu_count() or 4) // 4), help="flights at a time (default: %(default)s)")
    p.add_argument("--save", action="store_true", help="store the best values in the site file")
    a = ap.parse_args(argv)
    if a.cmd == "add":
        add(a.name, a.lat, a.lon, a.wind_from, a.launch)
    elif a.cmd == "walk":
        import_walk(a.name, a.file, a.height)
    elif a.cmd == "pick":
        from dsoar.tools import pick  # it imports this module

        pick.serve(a.name)
    elif a.cmd == "install":
        install(a.name)
    elif a.cmd == "list":
        for f in sorted(SITES.glob("*.toml")):
            s = load(f.stem)
            print(f"{f.stem:20} {s['lat']:.5f}, {s['lon']:.5f}  wind from {s['wind_from']:.0f}  "
                  + " ".join(f"{k}={v}" for k, v in s["params"].items()))
    else:
        tune(a.name, a.grid, a.W.split(","), a.T, a.repeat, a.jobs, a.save)


if __name__ == "__main__":
    sys.exit(main())
