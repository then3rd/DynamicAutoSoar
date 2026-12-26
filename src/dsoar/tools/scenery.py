"""dsoar-scenery: real places (USA) as PicaSim sceneries, each with its own tuning, in sites/<name>.toml.

    dsoar-scenery add MyRidge 40.3274 -111.9793 --wind-from 225   # pin on the crest; fetches USGS elevation
    dsoar-scenery list
    dsoar-scenery tune MyRidge RDG_S=10,20,30 ZOFS=1,3 --save     # headless flights, best values into the file
    SCENERY=MyRidge just picasim 11 --rc                          # fly it: installs it and uses its tuning

A site file has lat, lon (the pin), wind_from (deg true), launch (m upwind of the pin: where you stand and launch),
optionally side (m to the left of the pin facing the wind), h_engage (height above the crest at which the test pilot
asks for DS) and [params], DS params as in docs/params.md without the DS_ prefix.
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

from dsoar.sim.picasim import load_site

ROOT = Path(__file__).resolve().parents[3]
SITES = ROOT / "sites"
DATA = ROOT / "external/picasim/squashfs-root/usr/share/picasim/data"
BASE = "MountainsDynamicSoaring3D"  # everything but place and wind comes from this stock scenery
DEP = "https://elevation.nationalmap.gov/arcgis/rest/services/3DEPElevation/ImageServer/exportImage"
NX, DX = 1025, 2.0  # PicaSim needs 2^k + 1 points
HALF = (NX - 1) / 2 * DX
WIND = "11"


def load(name: str) -> dict:
    path = SITES / f"{name}.toml"
    if not path.exists():
        raise SystemExit(f"no {path}; known: {', '.join(sorted(p.stem for p in SITES.glob('*.toml'))) or 'none'}")
    return tomllib.loads(path.read_text())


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
    k = 1 / math.cos(math.radians(site["lat"]))
    x, y = r * math.radians(site["lon"]), r * math.asinh(math.tan(math.radians(site["lat"])))
    h = (HALF + 50) * k
    n = round(2 * h / k)
    q = {"bbox": f"{x - h},{y - h},{x + h},{y + h}", "bboxSR": 3857, "imageSR": 3857, "size": f"{n},{n}", "format": "tiff",
         "pixelType": "F32", "interpolation": "RSP_BilinearInterpolation", "f": "image"}
    with urllib.request.urlopen(f"{DEP}?{urllib.parse.urlencode(q)}", timeout=180) as f:
        data = f.read()
    if data[:2] not in (b"II", b"MM"):
        raise SystemExit(f"USGS sent no elevation: {data[:300]!r}")
    write(dem, data)


def heights(site: dict, dem: Path) -> np.ndarray:
    """AMSL heights z[north, west] around the pin."""
    h = HALF + DX / 2
    with tempfile.TemporaryDirectory() as t:
        subprocess.run(["gdalwarp", "-q", "-t_srs", f"+proj=aeqd +lat_0={site['lat']} +lon_0={site['lon']} +units=m",
                        "-te", *map(str, (-h, -h, h, h)), "-tr", str(DX), str(DX), "-r", "bilinear", "-ot", "Float32",
                        "-dstnodata", "-99999", "-of", "ENVI", dem, f"{t}/z"], check=True, timeout=300)
        z = np.fromfile(f"{t}/z", "<f4").reshape(NX, NX)  # rows north to south, columns west to east
    if not np.isfinite(z).all() or z.min() < -500 or z.min() == z.max():
        raise SystemExit(f"no complete elevation data there (USA only): see {dem}")
    return z[::-1, ::-1]


def scenery(site: dict, name: str, z: np.ndarray, base: str) -> tuple[bytes, str, str]:
    """PicaSim's height map, Panorama.xml and environment. PicaSim axes here: x north, y west, z above the lowest point."""
    z = z - z.min()
    hi, a = float(z.max()), math.radians(site["wind_from"])
    up, side = site["launch"], site.get("side", 0.0)
    x, y = up * math.cos(a) + side * math.sin(a), side * math.cos(a) - up * math.sin(a)
    eye = float(z[round((x + HALF) / DX), round((y + HALF) / DX)]) + 1.7
    folder = f"SystemData/Panoramas/{name}"
    pan = (f'<?xml version="1.0" ?>\n<Panorama heightmapFile="{folder}/heightmap.raw" nx="{NX}" dx="{DX}" minZ="0" '
           f'maxZ="{hi:.3f}" pinX="0" pinY="0" windBearing="{-site["wind_from"]}" plainHeight="0"/>\n')
    for k, v in {"mTitle": name, "mInfo": f"{site['lat']}, {site['lon']} (USGS elevation)",
                 "mObserverPosition.x": f"{x:.3f}", "mObserverPosition.y": f"{y:.3f}",
                 "mObserverPosition.z": f"{eye:.3f}", "mWindBearing": -site["wind_from"], "mPlainHeight": 0,
                 "mTerrainSize": 2 * HALF, "mPanoramaName": folder}.items():
        base, n = re.subn(rf'(\s{re.escape(k)}=")[^"]*"', rf'\g<1>{v}"', base)
        assert n == 1, k
    return np.round(z.T / hi * 65535).astype("<u2").tobytes(), pan, base  # x runs fastest in the file


def install(name: str) -> None:
    site, dem, envs = load(name), ROOT / f"external/terrain/{name}/dem.tif", DATA / "SystemSettings/Environment"
    if not envs.exists():
        raise SystemExit("PicaSim is not unpacked yet: run `just picasim` once")
    if not dem.exists():
        print(f"{name}: fetching elevation from USGS")
        fetch(site, dem)
    raw, pan, env = scenery(site, name, heights(site, dem), (envs / f"{BASE}.xml").read_text())
    folder = DATA / "SystemData/Panoramas" / name
    write(folder / "heightmap.raw", raw)
    write(folder / "Panorama.xml", pan.encode())
    write(envs / f"{name}.xml", env.encode())


def add(name: str, lat: float, lon: float, wind_from: float, launch: float) -> None:
    path = SITES / f"{name}.toml"
    if not re.fullmatch(r"[A-Za-z0-9_-]+", name) or name.startswith("dsoar"):
        raise SystemExit("name: letters, digits, - and _ only, and not dsoar...")
    if path.exists() or (DATA / "SystemSettings/Environment" / f"{name}.xml").exists():
        raise SystemExit(f"{name} exists already")
    text = (f"lat = {lat}  # pin, on the crest\nlon = {lon}\nwind_from = {wind_from}  # deg true\n"
            f"launch = {launch}  # m upwind of the pin\nh_engage = 20.0  # m above the crest: the test pilot asks for DS\n\n"
            "[params]\nRIDGE = 1\n")
    write(path, text.encode())
    try:
        install(name)
    except BaseException:
        path.unlink()
        raise
    s = load_site(DATA, name)
    off = float(np.hypot(*s.crest[:2]))
    print(f"{path.relative_to(ROOT)}: crest {off:.0f} m from the pin, lee azimuth {s.lee_az:.0f} deg")
    if off > 40 or abs((s.lee_az - wind_from) % 360 - 180) > 30:
        print("warning: the pin is not close to a crest that faces this wind; check both")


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
