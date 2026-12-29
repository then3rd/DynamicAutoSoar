"""Ground walked with a GPS, as a correction to the USGS elevation (`dsoar-scenery walk`).

Reads GPX, CSV (lat,lon,alt; optionally acc in m) and ArduPilot .bin logs. The points are kept in sites/walks/<name>.csv.
GPS and USGS heights have different zero levels, so each track's median offset is removed. A walk therefore shows the
shape of the ground, not its absolute height.
"""

from __future__ import annotations

import csv
import math
import xml.etree.ElementTree as ET
from pathlib import Path

import numpy as np

from dsoar.sim.picasim import _bilinear

MAX_ACC = 5.0  # m, or HDOP: worse points are dropped
MAX_SPEED = 4.0  # m/s: faster is flying or driving (.bin only)
FULL, REACH = 5.0, 15.0  # m from the track: full correction up to FULL, none from REACH on


def offset(lat0, lon0, lat, lon):
    """(north, east) of a point from a nearby one, m, on the WGS84 ellipsoid."""
    p, e2 = np.radians((np.asarray(lat) + lat0) / 2), 0.00669438
    w = 1 - e2 * np.sin(p) ** 2
    return (np.radians(np.asarray(lat) - lat0) * 6378137.0 * (1 - e2) / w**1.5,
            np.radians(np.asarray(lon) - lon0) * 6378137.0 * np.cos(p) / np.sqrt(w))


def read_gpx(path: Path) -> tuple[list, int]:
    pts, bad = [], 0
    for el in ET.parse(path).iter():
        if el.tag.split("}")[-1] not in ("trkpt", "rtept", "wpt"):
            continue
        sub = {c.tag.split("}")[-1]: (c.text or "").strip() for c in el}
        if not sub.get("ele") or sub.get("fix") in ("none", "2d") or float(sub.get("hdop") or 0) > MAX_ACC:
            bad += 1
            continue
        pts.append((float(el.get("lat")), float(el.get("lon")), float(sub["ele"])))
    return pts, bad


def read_csv(path: Path) -> tuple[list, int]:
    with open(path, newline="") as f:
        rows = list(csv.DictReader(f))
    if rows and not {"lat", "lon", "alt"} <= rows[0].keys():
        raise SystemExit(f"{path}: needs the columns lat,lon,alt")
    good = [r for r in rows if r["alt"] and float(r.get("acc") or 0) <= MAX_ACC]
    return [(float(r["lat"]), float(r["lon"]), float(r["alt"])) for r in good], len(rows) - len(good)


def from_messages(msgs) -> tuple[list, int]:
    """Points of the first GPS from a log's GPS and GPA (accuracy) messages, as dicts."""
    pts, bad, acc = [], 0, 0.0
    for m in msgs:
        if m.get("I", 0) != 0:
            continue
        if m["mavpackettype"] == "GPA":
            acc = max(m["HAcc"], m["VAcc"])
        elif m["Status"] < 3 or acc > MAX_ACC or m["Spd"] > MAX_SPEED:
            bad += 1
        else:
            pts.append((m["Lat"], m["Lng"], m["Alt"]))
    return pts, bad


def read_bin(path: Path) -> tuple[list, int]:
    from pymavlink import mavutil

    log = mavutil.mavlink_connection(str(path))
    return from_messages(m.to_dict() for m in iter(lambda: log.recv_match(type=["GPS", "GPA"]), None))


READERS = {".gpx": read_gpx, ".csv": read_csv, ".bin": read_bin}


def read(path: Path) -> tuple[np.ndarray, int]:
    """Points (N, 3) lat, lon, alt, and how many were dropped."""
    if path.suffix.lower() not in READERS:
        raise SystemExit(f"{path}: need one of {', '.join(READERS)}")
    if not path.exists():
        raise SystemExit(f"no {path}")
    pts, bad = READERS[path.suffix.lower()](path)
    if not pts:
        raise SystemExit(f"{path}: no usable points with a height ({bad} dropped)")
    return np.array(pts), bad


def load(path: Path) -> list[np.ndarray]:
    """The stored tracks, each (N, 3) lat, lon, alt."""
    if not path.exists():
        raise SystemExit(f"no {path}: import a walk first")
    with open(path, newline="") as f:
        a = np.array([[float(r[k]) for k in ("track", "lat", "lon", "alt")] for r in csv.DictReader(f)])
    return [a[a[:, 0] == t, 1:] for t in np.unique(a[:, 0])]


def dump(tracks: list[np.ndarray]) -> bytes:
    return ("track,lat,lon,alt\n" + "".join(f"{i},{a:.8f},{b:.8f},{c:.3f}\n" for i, t in enumerate(tracks, 1)
                                             for a, b, c in t)).encode()


def residuals(z: np.ndarray, dx: float, lat0: float, lon0: float, track: np.ndarray):
    """The track's points on the map z[north, west] centred on lat0, lon0: (north, west) and height above the map."""
    n, e = offset(lat0, lon0, track[:, 0], track[:, 1])
    p = np.stack([n, -e], axis=1)
    on = np.abs(p).max(axis=1) < (z.shape[0] - 1) / 2 * dx
    return p[on], track[on, 2] - _bilinear(z, dx, p[on])


def blend(z: np.ndarray, dx: float, lat0: float, lon0: float, tracks: list[np.ndarray]) -> np.ndarray:
    """The map with the walked shape near the tracks, fading back to the map at REACH."""
    cells: dict[tuple[int, int], list[float]] = {}
    mid = (z.shape[0] - 1) / 2
    for t in tracks:
        p, r = residuals(z, dx, lat0, lon0, t)
        if len(r):
            for (i, j), v in zip(np.rint(p / dx + mid).astype(int).tolist(), r - np.median(r)):
                cells.setdefault((i, j), []).append(v)
    if not cells:
        raise SystemExit("the walk has no points in this area")
    k = math.ceil(REACH / dx)
    a = np.arange(-k, k + 1) * dx
    d = np.hypot(a[:, None], a[None, :])
    w = np.maximum(1 - d / REACH, 0) ** 2 / (d * d + 1) ** 2
    pad = tuple(s + 2 * k for s in z.shape)
    total, weight, near = np.zeros(pad), np.zeros(pad), np.full(pad, np.inf)
    for (i, j), v in cells.items():
        box = np.s_[i:i + 2 * k + 1, j:j + 2 * k + 1]
        total[box] += w * np.median(v)
        weight[box] += w
        near[box] = np.minimum(near[box], d)
    inner = np.s_[k:-k, k:-k]
    total, weight, near = total[inner], weight[inner], near[inner]
    u = np.clip((REACH - near) / (REACH - FULL), 0, 1)
    return z + np.divide(total, weight, out=np.zeros_like(z, dtype=float), where=weight > 0) * u * u * (3 - 2 * u)


def report(z: np.ndarray, dx: float, lat0: float, lon0: float, track: np.ndarray) -> str:
    p, r = residuals(z, dx, lat0, lon0, track)
    if not len(r):
        return "warning: no points in the site's area"
    med = float(np.median(r))
    rms = float(np.sqrt(np.mean((r - med) ** 2)))
    gap = float(np.hypot(*np.diff(p, axis=0).T).max()) if len(p) > 1 else 0.0
    size = np.ptp(p, axis=0)
    text = (f"{len(r)} points in the area, over {size[0]:.0f} m north-south by {size[1]:.0f} m east-west, largest gap {gap:.0f} m\n"
            f"against USGS: offset {med:+.2f} m (will be removed), scatter {rms:.2f} m RMS")
    if rms > 1:
        text += "\nwarning: scatter over 1 m. Unless the ground has changed, USGS is better than this walk"
    return text
