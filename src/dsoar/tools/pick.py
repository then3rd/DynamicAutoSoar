"""The map page of `dsoar-scenery pick`: a local web server that previews and saves a site's area."""

from __future__ import annotations

import base64
import json
import math
import secrets
import struct
import webbrowser
import zlib
from http.server import BaseHTTPRequestHandler, ThreadingHTTPServer
from pathlib import Path

import numpy as np

from dsoar.sim.picasim import survey
from dsoar.tools import scenery as sc
from dsoar.tools import walk


def to_site(q: dict) -> dict:
    """Site values from what the page sends: area, pin and launch point in lat, lon."""
    (alat, alon), (lat, lon), at = ([round(float(x), 7) for x in q[k]] for k in ("area", "pin", "launch"))
    wind = round(float(q["wind_from"]) % 360, 1)
    if not all(map(math.isfinite, (alat, alon, lat, lon, *at, wind))):
        raise SystemExit("not a number")
    n, e = walk.offset(lat, lon, *at)
    a = math.radians(wind)
    site = {"lat": lat, "lon": lon, "wind_from": wind, "launch": round(float(n * math.cos(a) + e * math.sin(a)), 1),
            "side": round(float(n * math.sin(a) - e * math.cos(a)), 1),
            "area": {"lat": alat, "lon": alon, "size": round(float(q["size"]))}}
    if q.get("walk"):
        if q["walk"] not in walks():
            raise SystemExit(f"no walk {q['walk']}")
        site["walk"] = q["walk"]
    sc.check(site)
    return site


def walks() -> list[str]:
    return sorted(p.stem for p in (sc.SITES / "walks").glob("*.csv"))


def shade(z: np.ndarray, dx: float) -> np.ndarray:
    """Shaded relief, light from the north-west, rows north to south and columns west to east."""
    n, w = np.gradient(z, dx)
    light = (0.5 * (n + w) * -1 + 0.7) / np.sqrt(1 + n * n + w * w)
    return (np.clip(light, 0, 1) * 255).astype(np.uint8)[::-2, ::-2]


def png(img: np.ndarray) -> bytes:
    """Greyscale PNG. Not drawn in the page: browsers that resist fingerprinting add noise to a canvas."""
    def chunk(kind: bytes, data: bytes) -> bytes:
        return struct.pack(">I", len(data)) + kind + data + struct.pack(">I", zlib.crc32(kind + data))

    h, w = img.shape
    return (b"\x89PNG\r\n\x1a\n" + chunk(b"IHDR", struct.pack(">IIBBBBB", w, h, 8, 0, 0, 0, 0))
            + chunk(b"IDAT", zlib.compress(np.insert(img, 0, 0, axis=1).tobytes())) + chunk(b"IEND", b""))


def preview(q: dict) -> dict:
    site = to_site(q)
    usgs = sc.ground(site, "preview")
    z, dx = sc.walked(site, usgs), sc.grid(site)[3]

    def look(z):
        return survey(z, dx, sc.pin(site), 0.0, -site["wind_from"])

    out = {"shade": base64.b64encode(png(shade(z, dx))).decode(), "text": sc.crest_report(site, look(z)),
           "usgs": look(usgs).profile}
    if site.get("walk"):
        out["walk"] = look(z).profile
        out["text"] += f"\nthe walk changes the ground by up to {np.abs(z - usgs).max():.1f} m"
    return out


def save(q: dict, opened: set[str]) -> dict:
    """Write the site file. Only a new name or a site opened in this session, so none is overwritten by mistake."""
    name, site = q["name"], to_site(q)
    path = sc.SITES / f"{name}.toml"
    if name not in opened:
        sc.check_name(name)
    sc.ground(site, name)  # fails if there is no elevation
    text = path.read_text() if path.exists() else sc.new_text(site["lat"], site["lon"], site["wind_from"], site["launch"])
    sc.write(path, sc.with_head(text, {"walk": None} | site).encode())
    opened.add(name)
    return {"text": f"saved to {path.relative_to(sc.ROOT)}. If the ground, pin or wind changed, tune again: just scenery tune {name} ..."}


def start(name: str) -> dict:
    """What the page shows first."""
    tracks = {w: [t[:: len(t) // 3000 + 1, :2].tolist() for t in walk.load(sc.SITES / f"walks/{w}.csv")] for w in walks()}
    out = {"name": name, "walks": tracks, "sizes": sc.SIZES, "margin": sc.MARGIN, "points": sc.NX - 1}
    if name and (sc.SITES / f"{name}.toml").exists():
        site = sc.load(name)
        lat, lon, half, _ = sc.grid(site)
        a, up, side = math.radians(site["wind_from"]), site["launch"], site.get("side", 0.0)
        n, e = up * math.cos(a) + side * math.sin(a), up * math.sin(a) - side * math.cos(a)
        kn, ke = walk.offset(site["lat"], site["lon"], site["lat"] + 1e-3, site["lon"] + 1e-3)
        out |= {"area": [lat, lon], "size": 2 * half, "pin": [site["lat"], site["lon"]], "wind_from": site["wind_from"],
                "launch": [site["lat"] + n / kn * 1e-3, site["lon"] + e / ke * 1e-3], "walk": site.get("walk", "")}
    elif name in tracks:
        out |= {"view": np.concatenate(tracks[name]).mean(axis=0).tolist(), "walk": name}
    elif name:
        sc.check_name(name)
    return out


def server(name: str) -> ThreadingHTTPServer:
    first, token = start(name), secrets.token_urlsafe(16)
    opened = {name} if "pin" in first else set()
    page = Path(__file__).with_name("pick.html").read_text()
    page = page.replace("/*START*/null", json.dumps(first | {"token": token}).replace("<", "\\u003c")).encode()

    class Handler(BaseHTTPRequestHandler):
        def reply(self, code: int, kind: str, body: bytes) -> None:
            self.send_response(code)
            self.send_header("Content-Type", kind)
            self.send_header("Content-Length", str(len(body)))
            self.end_headers()
            self.wfile.write(body)

        def local(self) -> bool:  # other web pages must not get in, also not by pointing their name at 127.0.0.1
            return self.headers.get("Host") == f"127.0.0.1:{self.server.server_port}"

        def do_GET(self):
            ok = self.path == "/" and self.local()
            self.reply(200 if ok else 404, "text/html; charset=utf-8", page if ok else b"")

        def do_POST(self):
            if not self.local() or self.headers.get("X-Token") != token or self.path not in ("/preview", "/save"):
                self.reply(403, "application/json", b"{}")
                return
            try:
                q = json.loads(self.rfile.read(int(self.headers["Content-Length"])))
                out = preview(q) if self.path == "/preview" else save(q, opened)
            except (SystemExit, Exception) as e:  # noqa: BLE001 - the page shows it; the server goes on
                out = {"error": str(e) or type(e).__name__}
            self.reply(200, "application/json", json.dumps(out).encode())

        def log_message(self, *_):
            pass

    return ThreadingHTTPServer(("127.0.0.1", 0), Handler)


def serve(name: str) -> None:
    with server(name) as s:
        url = f"http://127.0.0.1:{s.server_port}/"
        print(f"{url}  (Ctrl-C ends it)", flush=True)
        webbrowser.open(url)
        try:
            s.serve_forever()
        except KeyboardInterrupt:
            print()
