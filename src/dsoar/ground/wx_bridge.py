"""dsoar-wx: crest anemometer -> filtered wind statistics -> aircraft (MAVLink), with CSV recording.

    dsoar-wx --config src/dsoar/ground/config.yaml
    dsoar-wx --driver udp_json --url tcp:127.0.0.1:5762            # SITL + station emulator
"""

from __future__ import annotations

import argparse
import asyncio
import contextlib
import csv
import time
from pathlib import Path

import yaml

from .drivers.base import make
from .filters import WindFilter
from .uplink import Uplink

DEFAULTS = {
    "driver": {"type": "udp_json", "port": 14660},
    "mast_offset_deg": 0.0,
    "stale_s": 3.0,
    "min_rate_hz": 0.5,
    "send_hz": 2.0,
    "uplink": {"url": "udpout:127.0.0.1:14550", "target_system": 1, "target_component": 1,
               "source_system": 252, "sim": False},
    "log_dir": "logs/wx",
}


def load_config(path: str | None, overrides: dict) -> dict:
    cfg = {k: (dict(v) if isinstance(v, dict) else v) for k, v in DEFAULTS.items()}
    if path:
        user = yaml.safe_load(Path(path).read_text()) or {}
        for k, v in user.items():
            if isinstance(v, dict) and isinstance(cfg.get(k), dict) and k != "driver":
                cfg[k].update(v)
            else:
                cfg[k] = v
    for k, v in overrides.items():
        if v is None:
            continue
        if k == "url":
            cfg["uplink"]["url"] = v
        elif k == "driver":
            cfg["driver"] = {"type": v}
    return cfg


def _open_logs(log_dir: Path, stack: contextlib.ExitStack):
    log_dir.mkdir(parents=True, exist_ok=True)
    stamp = time.strftime("%Y%m%d-%H%M%S")
    raw = stack.enter_context(open(log_dir / f"raw-{stamp}.csv", "w", newline=""))  # noqa: SIM115
    sent = stack.enter_context(open(log_dir / f"sent-{stamp}.csv", "w", newline=""))  # noqa: SIM115
    return raw, sent


async def run(cfg: dict, duration: float | None = None) -> Uplink:
    drv = make(cfg["driver"])
    filt = WindFilter(cfg["stale_s"], cfg["min_rate_hz"], cfg["mast_offset_deg"])
    up = Uplink(**cfg["uplink"])
    files = contextlib.ExitStack()
    raw_f, sent_f = _open_logs(Path(cfg["log_dir"]), files)
    raw_w = csv.writer(raw_f)
    raw_w.writerow(["t", "unix", "speed", "dir_from"])
    sent_w = csv.writer(sent_f)
    sent_w.writerow(["t", "unix", "seq", "w10", "dir10", "gust", "w60", "sigma_u", "sigma_dir", "n", "rate_hz",
                     "healthy", "age", "rtt_ms"])

    async def reader():
        async for s in drv.samples():
            filt.add(s)
            raw_w.writerow([f"{s.t:.3f}", f"{time.time():.3f}", f"{s.speed:.3f}", f"{s.dir_from:.1f}"])

    async def sender():
        period = 1.0 / cfg["send_hz"]
        while True:
            await asyncio.sleep(period)
            st = filt.stats(time.monotonic())
            if st is None:
                continue
            seq = up.send(st)
            sent_w.writerow([f"{st.t:.3f}", f"{time.time():.3f}", seq, f"{st.w10:.2f}", f"{st.dir10:.1f}",
                             f"{st.gust:.2f}", f"{st.w60:.2f}", f"{st.sigma_u:.2f}", f"{st.sigma_dir:.1f}", st.n,
                             f"{st.rate_hz:.1f}", int(st.healthy), f"{st.age:.2f}", f"{up.rtt_ms:.0f}"])

    async def acker():
        while True:
            up.poll()
            await asyncio.sleep(0.05)

    async def status():
        while True:
            await asyncio.sleep(2.0)
            st = filt.stats(time.monotonic())
            raw_f.flush()
            sent_f.flush()
            if st:
                print(f"W10 {st.w10:5.1f} m/s  dir {st.dir10:5.1f}  gust {st.gust:5.1f}  W60 {st.w60:5.1f}  "
                      f"sd {st.sigma_u:4.1f}  sdir {st.sigma_dir:4.1f}  {st.rate_hz:4.1f} Hz  "
                      f"{'OK ' if st.healthy else 'BAD'}  sent {up.sent} ack {up.acked} nak {up.denied} "
                      f"rtt {up.rtt_ms:.0f} ms  link {up.link_age():.1f} s", flush=True)
            else:
                print("no anemometer data", flush=True)

    tasks = [asyncio.create_task(c()) for c in (reader, sender, acker, status)]
    try:
        if duration is None:
            await asyncio.gather(*tasks)
        else:
            await asyncio.sleep(duration)
    finally:
        for t in tasks:
            t.cancel()
        files.close()
    return up


def main(argv=None):
    ap = argparse.ArgumentParser(description=__doc__, formatter_class=argparse.RawDescriptionHelpFormatter)
    ap.add_argument("--config", help="YAML config (see src/dsoar/ground/config.yaml)")
    ap.add_argument("--url", help="MAVLink URL, e.g. udpout:127.0.0.1:14550, tcp:127.0.0.1:5762")
    ap.add_argument("--driver", help="driver type shortcut with defaults (udp_json, nmea_mwv, modbus, replay)")
    a = ap.parse_args(argv)
    cfg = load_config(a.config, {"url": a.url, "driver": a.driver})
    try:
        asyncio.run(run(cfg))
    except KeyboardInterrupt:
        pass


if __name__ == "__main__":
    main()
