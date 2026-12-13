import asyncio
import csv
import os
import socket
import threading

import pytest

from dsoar.ground.drivers.modbus_ultrasonic import crc16, parse_response, read_request
from dsoar.ground.drivers.nmea_mwv import parse_mwv
from dsoar.ground.drivers.udp_json import parse_datagram
from dsoar.ground.filters import Sample, WindFilter, circular_mean_deg, yamartino_deg
from dsoar.ground.uplink import CMD_DS_WIND, Uplink
from dsoar.ground.wx_bridge import load_config, run

os.environ.setdefault("MAVLINK20", "1")
from pymavlink import mavutil


def nmea(body: str) -> str:
    cs = 0
    for ch in body:
        cs ^= ord(ch)
    return f"${body}*{cs:02X}"


def test_circular_mean_wraps():
    d = circular_mean_deg([350, 10])
    assert min(d, 360 - d) < 1e-6
    assert circular_mean_deg([80, 100]) == pytest.approx(90)
    assert yamartino_deg([90, 90, 90]) == pytest.approx(0, abs=1e-6)
    assert yamartino_deg([80, 100, 80, 100]) == pytest.approx(10, rel=0.05)


def test_filter_stats_gust_and_staleness():
    f = WindFilter(stale_s=3.0)
    t = 0.0
    for i in range(240):  # 60 s at 4 Hz, 10 m/s with a 3 s 16 m/s gust in the middle
        t = i * 0.25
        f.add(Sample(t, 16.0 if 30 <= t < 33 else 10.0, 270.0))
    st = f.stats(t)
    assert st.healthy and st.w10 == pytest.approx(10)
    assert st.gust == pytest.approx(16, abs=0.6)
    assert 10 < st.w60 < 10.5 and st.sigma_u > 0.5
    assert st.rate_hz == pytest.approx(4, rel=0.05)
    assert not f.stats(t + 5).healthy


def test_filter_mast_offset():
    f = WindFilter(mast_offset_deg=15)
    f.add(Sample(0, 8, 350))
    assert f.stats(0).dir10 == pytest.approx(5)


def test_nmea_mwv():
    s = parse_mwv(nmea("WIMWV,271.0,R,19.4,N,A"), 1.0)
    assert s.dir_from == 271.0 and s.speed == pytest.approx(19.4 * 0.514444)
    assert parse_mwv(nmea("WIMWV,90,R,5.0,M,A"), 0).speed == 5.0
    assert parse_mwv(nmea("WIMWV,90,R,5.0,M,V"), 0) is None  # invalid flag
    assert parse_mwv("$WIMWV,90,R,5.0,M,A*00", 0) is None  # bad checksum


def test_modbus_frames():
    assert read_request(1, 3, 0, 2).hex() == "010300000002c40b"
    body = bytes([1, 3, 4, 0x03, 0xE8, 0x01, 0x0E])  # 1000 -> 10.00 m/s, 270 deg
    resp = body + crc16(body).to_bytes(2, "little")
    assert parse_response(resp, 1, 3, 2) == [1000, 270]
    assert parse_response(resp[:-1] + b"\x00", 1, 3, 2) is None


def test_udp_json():
    assert parse_datagram(b'{"spd": 7.5, "dir": 370}', 2.0) == Sample(2.0, 7.5, 10.0)
    assert parse_datagram(b"junk", 0) is None


def free_port() -> int:
    s = socket.socket(socket.AF_INET, socket.SOCK_DGRAM)
    s.bind(("127.0.0.1", 0))
    p = s.getsockname()[1]
    s.close()
    return p


class FakeVehicle(threading.Thread):
    """Receives COMMAND_LONG 31010 on UDP and ACKs it like ds_soar.lua (result_param2 = seq)."""

    def __init__(self, port: int):
        super().__init__(daemon=True)
        self.m = mavutil.mavlink_connection(f"udpin:127.0.0.1:{port}", source_system=1, source_component=1)
        self.got = []
        self.stop = False

    def run(self):
        while not self.stop:
            msg = self.m.recv_match(type="COMMAND_LONG", blocking=True, timeout=0.2)
            if msg is None or msg.command != CMD_DS_WIND:
                continue
            self.got.append(msg)
            self.m.mav.command_ack_send(CMD_DS_WIND, 0, 0, int(msg.param6), msg.get_srcSystem(),
                                        msg.get_srcComponent())


def test_bridge_end_to_end(tmp_path):
    port = free_port()
    veh = FakeVehicle(port)
    veh.start()
    rec = tmp_path / "rec.csv"
    with open(rec, "w", newline="") as f:
        w = csv.writer(f)
        w.writerow(["t", "speed", "dir_from"])
        for i in range(40):
            w.writerow([i * 0.25, 9.0 + (i % 3), 265.0])
    cfg = load_config(None, {"url": f"udpout:127.0.0.1:{port}"})
    cfg["driver"] = {"type": "replay", "path": str(rec), "loop": True}
    cfg["log_dir"] = str(tmp_path / "logs")
    up: Uplink = asyncio.run(run(cfg, duration=2.8))
    veh.stop = True
    veh.join(1)
    assert up.sent >= 4 and len(veh.got) >= 4
    assert up.acked >= 3 and up.denied == 0
    assert up.rtt_ms < 100
    m = veh.got[-1]
    assert 9.0 <= m.param1 <= 11.0 and m.param2 == pytest.approx(265.0, abs=0.1) and m.param7 == 1.0
    assert m.get_srcSystem() == 252  # bridge's own sysid, not the GCS's
    assert any((tmp_path / "logs").glob("sent-*.csv"))
