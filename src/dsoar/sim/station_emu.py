"""Crest anemometer emulator: samples the ridge wind field at the mast and sends JSON datagrams to the
bridge's udp_json driver, so bench/SITL tests use the same bridge code path as the field.

    python -m dsoar.sim.station_emu --W 10 --gust 0.15 --dir-sigma 8 --port 14660
"""

from __future__ import annotations

import argparse
import json
import socket
import time

from .closedloop import station
from .windfield import RidgeWind


def main(argv=None):
    ap = argparse.ArgumentParser(description=__doc__, formatter_class=argparse.RawDescriptionHelpFormatter)
    ap.add_argument("--W", type=float, default=10.0)
    ap.add_argument("--dir-from", type=float, default=270.0)
    ap.add_argument("--lee-az", type=float, default=90.0)
    ap.add_argument("--gust", type=float, default=0.1)
    ap.add_argument("--dir-sigma", type=float, default=5.0)
    ap.add_argument("--mast", type=float, default=2.5)
    ap.add_argument("--rate", type=float, default=4.0)
    ap.add_argument("--host", default="127.0.0.1")
    ap.add_argument("--port", type=int, default=14660)
    a = ap.parse_args(argv)
    wf = RidgeWind(W=a.W, dir_from=a.dir_from, lee_az=a.lee_az, gust_sigma=a.gust, dir_sigma=a.dir_sigma)
    sock = socket.socket(socket.AF_INET, socket.SOCK_DGRAM)
    dt = 1.0 / a.rate
    while True:
        wf.step(dt)
        spd, d = station(wf, a.mast)
        sock.sendto(json.dumps({"spd": round(spd, 2), "dir": round(d, 1)}).encode(), (a.host, a.port))
        time.sleep(dt)


if __name__ == "__main__":
    main()
