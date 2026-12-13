"""ArduPilot SITL JSON physics backend: ridge wind field + 6DOF glider.

SITL sends a binary servo packet per physics step to UDP 9002; we step the model by 1/frame_rate and
reply with one JSON state line. Protocol: libraries/SITL/SIM_JSON.cpp and examples/JSON/readme.md.

    python -m dsoar.sim.json_backend --W 10 --dir-from 270 --lee-az 90
    sim_vehicle.py -v ArduPlane -f plane --model JSON:127.0.0.1 --custom-location=<crest lat,lon,alt,0> \\
        --add-param-file=vehicle/params/ds_common.parm --add-param-file=vehicle/params/ds_sitl.parm

The SITL home is the crest reference point, so JSON positions (NED from home) are the sim frame directly.
The glider starts at rest on the crest. Climb out with the SITL motor (THROTTLE), then glide.
"""

from __future__ import annotations

import argparse
import json
import socket
import struct

import numpy as np

from .glider import quat_from_euler
from .glider6dof import Airframe6, Glider6
from .windfield import RidgeWind

MAGIC16, MAGIC32 = 18458, 29569
FMT16, FMT32 = "<HHI16H", "<HHI32H"


def parse_servo_packet(data: bytes):
    """-> (frame_rate, frame_count, pwm tuple) or None."""
    if len(data) >= struct.calcsize(FMT16) and struct.unpack_from("<H", data)[0] == MAGIC16:
        _, rate, count, *pwm = struct.unpack_from(FMT16, data)
        return rate, count, pwm
    if len(data) >= struct.calcsize(FMT32) and struct.unpack_from("<H", data)[0] == MAGIC32:
        _, rate, count, *pwm = struct.unpack_from(FMT32, data)
        return rate, count, pwm
    return None


def state_json(t: float, s: dict) -> bytes:
    q = s["q"]
    d = {
        "timestamp": t,
        "imu": {"gyro": [float(x) for x in s["gyro"]], "accel_body": [float(x) for x in s["accel_body"]]},
        "position": [float(x) for x in s["p"]],
        "quaternion": [float(q[0]), float(q[1]), float(q[2]), float(q[3])],
        "velocity": [float(x) for x in s["v"]],
        "airspeed": float(s["tas"]),
    }
    return ("\n" + json.dumps(d, separators=(",", ":")) + "\n").encode()


class Backend:
    def __init__(self, wf: RidgeWind, af: Airframe6 | None = None, start_s: float = -5.0):
        self.wf = wf
        self.af = af or Airframe6()
        self.start_s = start_s
        self.last_count = None
        self.reset()

    def reset(self):
        lee = self.wf.lee_unit()
        s0 = self.start_s
        h0 = float(self.wf.terrain_h(s0))
        p = np.array([s0 * lee[0], s0 * lee[1], -h0])
        # on the ground, nose into the wind
        yaw = np.radians(self.wf.dir_from)
        self.g = Glider6(self.af, self.wf, p, np.zeros(3), quat_from_euler(0, 0, yaw))
        self.t = 0.0

    def terrain_h(self, p):
        s, _ = self.wf.to_ridge(p)
        return float(self.wf.terrain_h(s))

    def handle(self, data: bytes) -> bytes | None:
        pkt = parse_servo_packet(data)
        if pkt is None:
            return None
        rate, count, pwm = pkt
        if self.last_count is not None and count < self.last_count:
            self.reset()  # SITL restarted
        if count != self.last_count:
            dt = 1.0 / max(rate, 1)
            d_cmd, thr = Glider6.pwm_to_cmd(pwm, self.af)
            self.wf.step(dt)
            self.g.step(dt, d_cmd, thr, ground=self.terrain_h)
            self.t += dt
            self.last_count = count
        return state_json(self.t, self.g.sensors())


def main(argv=None):
    ap = argparse.ArgumentParser(description=__doc__, formatter_class=argparse.RawDescriptionHelpFormatter)
    ap.add_argument("--W", type=float, default=10.0)
    ap.add_argument("--dir-from", type=float, default=270.0)
    ap.add_argument("--lee-az", type=float, default=90.0)
    ap.add_argument("--delta0", type=float, default=2.0)
    ap.add_argument("--gust", type=float, default=0.0)
    ap.add_argument("--port", type=int, default=9002)
    a = ap.parse_args(argv)
    wf = RidgeWind(W=a.W, dir_from=a.dir_from, lee_az=a.lee_az, delta0=a.delta0, gust_sigma=a.gust)
    be = Backend(wf)
    sock = socket.socket(socket.AF_INET, socket.SOCK_DGRAM)
    sock.bind(("0.0.0.0", a.port))
    print(f"JSON backend on udp {a.port}: W={a.W} from {a.dir_from}, lee {a.lee_az}")
    while True:
        data, addr = sock.recvfrom(256)
        out = be.handle(data)
        if out:
            sock.sendto(out, addr)


if __name__ == "__main__":
    main()
