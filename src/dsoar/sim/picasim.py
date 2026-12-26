"""Fly the vehicle's Lua state machine (ds/fsm.lua) in PicaSim, an independent RC slope-soaring simulator.

PicaSim supplies the aircraft, terrain and wind; none of dsoar's own physics is used. It listens on TCP
7777 when mEnableSocketController="1" in its settings.xml (off by default). We take over the sticks and
get one telemetry line per physics step (210 Hz, delivered in one batch per rendered frame).

    dsoar-picasim --data <PicaSim data dir> --T 120

PicaSim sends no gyro or accelerometer data, so both are differentiated from attitude and velocity.
It takes sticks, not rates, so `RateLoop` stands in for ArduPlane's rate controllers. Between
engagements `Pilot` slope-soars to height, then the DS switch goes high. With --rc a person launches, flies
and works the switches instead, from an RC transmitter plugged in as a USB joystick.

Frames: PicaSim is x, y, z-up with body x forward, y left, z up. We use N = x, E = -y, D = -z.
"""

from __future__ import annotations

import argparse
import csv
import fcntl
import math
import re
import signal
import socket
import struct
import time
import tomllib
import xml.etree.ElementTree as ET
from dataclasses import dataclass
from pathlib import Path
from typing import NamedTuple

import numpy as np
import serial

from .closedloop import Result
from .glider import G, quat_from_dcm
from .luahost import LuaHost

PORT = 7777
DT = 1.0 / 210.0  # PicaSim's physics step at its default mPhysicsSubsteps = 7
FLIP = np.array([1.0, -1.0, -1.0])  # PicaSim world/body axes <-> NED/FRD
AIL, ELE, RUD = 0, 1, 2  # PicaSim channels: + is roll right, nose down, yaw right
# PicaSim --plane name -> best-glide speed m/s, (L/D)max (fitted to telemetry), rate-loop gain scale
AIRCRAFT = {
    "Jart": (11.8, 22, 1), "Spirit26": (12.2, 23, 2), "Tigger": (10.5, 24, 1), "Neoslope": (10.1, 20, 1),
    "Ahi": (9.3, 19, 1), "Phase6": (10.3, 15.7, 1), "LeFish": (9.9, 17.4, 0.6), "Discus": (11.8, 24, 2),
    "ASW15": (14.2, 30, 3),
}


# --- link --------------------------------------------------------------------------------------------
@dataclass
class Sample:
    p: np.ndarray  # NED m, PicaSim world origin
    R: np.ndarray  # body FRD -> NED
    v: np.ndarray  # ground velocity NED
    va: np.ndarray  # air-relative velocity NED
    agl: float


def parse(line: str) -> Sample | None:
    w = line.split()
    if len(w) != 27 or w[2] != "Telemetry":
        return None

    def vec(i):
        return np.array([float(x) for x in w[i:i + 3]])

    x, z = vec(10), vec(14)
    R = FLIP[:, None] * np.column_stack([x, np.cross(z, x), z]) * FLIP
    # "wind" is the air velocity relative to the aircraft
    return Sample(vec(6) * FLIP, R, vec(20) * FLIP, -vec(24) * FLIP, float(w[18]))


class Link:
    def __init__(self, host: str = "127.0.0.1", port: int = PORT, wait: float = 0.0):
        t_end = time.monotonic() + wait
        while True:
            try:
                self.sock = socket.create_connection((host, port), 10.0)
                break
            except ConnectionRefusedError:
                if time.monotonic() > t_end:
                    raise
                time.sleep(0.5)
        self.buf = b""
        self.send("agent 0", "takecontrol", f"requesttelemetry {DT / 10:.6f}", "unpause")

    def send(self, *cmds: str) -> None:
        self.sock.sendall(("\n".join(cmds) + "\n").encode())

    def sticks(self, u) -> None:
        self.send(*(f"control {ch} {x:.4f}" for ch, x in zip((AIL, ELE, RUD), u)))

    def frame(self) -> list[Sample]:
        """Block for the next batch of telemetry, oldest first."""
        out: list[Sample] = []
        while not out:
            data = self.sock.recv(65536)
            if not data:
                raise ConnectionError("PicaSim closed the connection")
            *lines, self.buf = (self.buf + data).split(b"\n")
            out = [s for s in map(parse, (ln.decode() for ln in lines)) if s]
        return out

    def close(self) -> None:
        self.sock.close()


class Estimator:
    """Body rates and specific force by differencing over the last few physics steps."""

    def __init__(self, span: int = 4):
        self.span, self.h = span, []

    def update(self, samples: list[Sample]) -> tuple[np.ndarray, np.ndarray]:
        self.h = (self.h + samples)[-(self.span + 1):]
        a, b = self.h[0], self.h[-1]
        dt = (len(self.h) - 1) * DT
        if dt <= 0:
            return np.zeros(3), b.R.T @ np.array([0.0, 0.0, -G])
        W = a.R.T @ b.R
        w = np.array([W[2, 1] - W[1, 2], W[0, 2] - W[2, 0], W[1, 0] - W[0, 1]]) / (2 * dt)
        return w, b.R.T @ ((b.v - a.v) / dt - np.array([0.0, 0.0, G]))


class RateLoop:
    """Body-rate commands -> sticks. Feed-forward scales with 1/V (steady rate per stick grows with V),
    feedback with 1/V^2 (so does the control moment); less than that oscillates at loop speeds.
    `gain` stands in for the per-airframe autotune: larger models need more surface per deg/s."""

    def __init__(self, gain: float = 1.0, ff=(5.0, 5.0, 5.0), kp=(50.0, 100.0, 120.0), ki=(120.0, 350.0, 0.0)):
        self.ff, self.kp, self.ki = gain * np.array(ff), gain * np.array(kp), gain * np.array(ki)
        self.i = np.zeros(3)

    def update(self, w_cmd, w, tas: float, dt: float) -> np.ndarray:
        e = np.asarray(w_cmd) - w
        V = max(tas, 8.0)
        u = self.ff * w_cmd / V + (self.kp * e + self.i) / V**2
        self.i += np.where(np.abs(u) < 1.0, self.ki * e * dt, 0.0)
        return np.clip(u, -1, 1) * np.array([1.0, -1.0, 1.0])


# --- site --------------------------------------------------------------------------------------------
@dataclass
class Site:
    crest: np.ndarray  # NED, PicaSim world origin
    lee_az: float
    profile: list
    wind: float
    dir_from: float
    land: tuple | None = None  # landing point for the LAND switch: m downwind of the crest point, m along the crest

    def table(self) -> dict:
        t = {"name": "picasim", "lee_az": self.lee_az, "profile": self.profile}
        if self.land:
            s, c = self.land
            t["land"] = {"s": s, "c": c, "h": float(np.interp(s, *zip(*self.profile)))}
        return t


def _bilinear(z: np.ndarray, cell: float, p: np.ndarray) -> np.ndarray:
    g = np.clip(p / cell + (z.shape[0] - 1) / 2, 0, z.shape[0] - 1.001)
    i = g.astype(int)
    u, (x, y) = g - i, (i[..., 0], i[..., 1])
    a, b = u[..., 0], u[..., 1]
    return (z[x, y] * (1 - a) * (1 - b) + z[x + 1, y] * a * (1 - b) + z[x, y + 1] * (1 - a) * b
            + z[x + 1, y + 1] * a * b)


def survey(z: np.ndarray, cell: float, start_xy, wind: float, bearing: float, half_width: float = 30.0) -> Site:
    """Crest, crest-normal and lee profile near start_xy of a height map z[ix, iy] centred on the origin.

    The profile takes the highest ground within half_width either side, since a loop is that wide."""
    b = math.radians(bearing)
    to = np.array([-math.cos(b), -math.sin(b)])  # PicaSim's wind direction
    side = np.array([-to[1], to[0]])
    s, c = np.arange(-60, 61, 2.0), np.arange(-60, 61, 10.0)
    grid = np.asarray(start_xy) + s[:, None, None] * to + c[None, :, None] * side
    top = s[np.argmax(_bilinear(z, cell, grid), axis=0)]
    slope, s0 = np.polyfit(c, top, 1)
    n = to - slope * side
    n /= np.linalg.norm(n)
    along = np.array([-n[1], n[0]])
    s, c = np.arange(-200, 301, 5.0), np.arange(-half_width, half_width + 1, 5.0)
    crest = np.asarray(start_xy) + s0 * to
    h = _bilinear(z, cell, crest + s[:, None, None] * n + c[None, :, None] * along).max(axis=1)
    h0 = float(h[np.abs(s) < 30].max())
    return Site(np.array([crest[0], -crest[1], -h0]), math.degrees(math.atan2(-n[1], n[0])) % 360,
                [[float(a), float(b - h0)] for a, b in zip(s, h)], wind,
                (math.degrees(math.atan2(-to[1], to[0])) + 180) % 360)


def load_site(data: Path, scenery: str) -> Site:
    """Survey a PicaSim 3D-panorama scenery (the type the dynamic-soaring site uses) from its files."""
    text = (data / "SystemSettings" / "Environment" / f"{scenery}.xml").read_text()
    root = ET.fromstring("<r>" + text.split("?>", 1)[1] + "</r>")  # these files have several root elements
    env, ter = root.find("EnvironmentSettings").attrib, root.find("TerrainSettings").attrib
    if ter["mType"] != "4":
        raise SystemExit(f"{scenery}: only 3D panorama sceneries (terrain mType 4) are supported")
    pan = ET.parse(data / ter["mPanoramaName"] / "Panorama.xml").getroot().attrib
    n, lo, hi = int(pan["nx"]), float(pan["minZ"]), float(pan["maxZ"])
    raw = np.fromfile(data / pan["heightmapFile"], "<u2").reshape(n, n).T
    return survey(raw * (hi - lo) / 65535 + lo, float(pan["dx"]),
                  [float(pan.get(f"pin{k.upper()}", env[f"mObserverPosition.{k}"])) for k in "xy"],  # pin: ours, from sites/
                  float(env["mWindSpeed"]), float(env["mWindBearing"]))


# --- pilot -------------------------------------------------------------------------------------------
class Pilot:
    """Slope-soars back and forth upwind of the crest; asks for DS when high, fast and heading the right way."""

    def __init__(self, lua: LuaHost, site: Site, vc: float, h_engage: float, dirn: float = 1.0,
                 s_track: float = -15.0, half_leg: float = 70.0):
        self.gd, self.lua, self.vc, self.h_engage = lua.require("ds/guidance"), lua, vc, h_engage
        a = math.radians(site.lee_az)
        self.lee = np.array([math.cos(a), math.sin(a), 0.0])
        self.along = np.array([-self.lee[1], self.lee[0], 0.0])
        self.side, self.entry_side = 1.0, -1.0 if dirn >= 0 else 1.0
        self.s_track, self.half_leg, self.straight = s_track, half_leg, False  # straight: only fly out into the wind

    def update(self, p, va, q, tas, f_body, wind) -> tuple[np.ndarray, bool]:
        c, s, h = float(p @ self.along), float(p @ self.lee), -p[2]
        if c * self.side > self.half_leg:
            self.side = -self.side
        a = np.clip(np.clip((self.s_track - s) / 30.0, -1, 1) - wind / max(tas, 1.0), -0.95, 0.95)  # crab into the wind
        d = self.along * self.side * math.sqrt(1 - a * a) + self.lee * a
        if self.straight or va @ d < -0.2 * tas:
            d = -self.lee  # always turn away from the hill
        high = h > self.h_engage
        v_ref = max((1.6 if high else 1.1) * self.vc, 1.3 * wind)  # fast enough not to be blown over the back
        gamma = np.clip(0.04 * (tas - v_ref), -0.5, 0.35)
        d = d * math.cos(gamma) - np.array([0, 0, math.sin(gamma)])
        vec, x = self.lua.vec, self.lua.require("ds/geom").q_rotate(self.lua.quat(q), self.lua.vec([1, 0, 0]))
        lift = self.gd.lift_for_accel(self.gd.dir_accel(vec(d), vec(va), 0.8), x)
        rates = self.gd.rates_for_lift(lift, self.lua.table({"q": self.lua.quat(q), "tas": tas,
                                                             "f_body": vec(f_body)}),
                                       self.lua.table({"roll_tc": 0.25, "kn": 6, "nmax": 3, "lift_min": 0.2}))
        ready = high and self.side == self.entry_side and abs(c) < 40 and s < 20 and tas > 1.35 * self.vc
        return np.array(rates[:3]), ready


# --- radio -------------------------------------------------------------------------------------------
RADIO = re.compile("edgetx|opentx|radiomaster|zorro", re.IGNORECASE)  # some keyboards are joysticks too


class Radio(NamedTuple):
    sticks: tuple = (0.0, 0.0, 0.0)  # PicaSim channel order and signs
    ds: int = 0  # DS switch: 0 low, 1 mid, 2 high
    dirn: int = 0  # 1 clockwise, -1 counter-clockwise, 0 automatic
    launch: bool = False
    land: bool = False


class Joystick:
    """RC transmitter as a USB joystick (EdgeTX: CH1-8 are the axes, in order). Linux only.

    channels: aileron, elevator, rudder, DS switch, direction switch, launch switch, LAND switch;
    negative = reversed."""

    def __init__(self, channels=(1, 2, 4, 5, 6, 7, 8), path: str | None = None):
        self.check(channels)
        every = sorted(map(str, Path("/dev/input/by-id").glob("*-event-joystick")))
        found = [path] if path else [p for p in every if RADIO.search(p)]
        if not found:
            raise SystemExit("no radio found: switch it on, plug it in and choose 'USB Joystick (HID)' on it, "
                             "or 'USB Serial (VCP)' for call-outs"
                             + "".join(f"\n  other joystick, use with --joystick: {p}" for p in every))
        self.channels, self.path, self.stop = channels, found[0], False
        self.dev = open(self.path, "rb", buffering=0)  # noqa: SIM115
        time.sleep(0.3)  # the kernel has no positions until the first reports arrive

    @staticmethod
    def check(channels) -> None:
        if len(channels) != 7 or not all(1 <= abs(c) <= 8 for c in channels):
            raise SystemExit("--channels needs seven channel numbers from 1 to 8 (negative = reversed)")

    def axis(self, ch: int) -> float:
        # EVIOCGABS: the present position, without the centre dead zone that /dev/input/js* adds
        raw = fcntl.ioctl(self.dev, 0x80184540 + abs(ch) - 1, bytes(24))
        x, lo, hi = struct.unpack_from("3i", raw)
        return math.copysign(1, ch) * (2 * (x - lo) / (hi - lo) - 1) if hi > lo else 0.0

    def say(self, *sounds: str) -> None:
        """A joystick cannot receive anything."""

    def read(self) -> Radio | None:
        """None once the session is over: stopped or unplugged."""
        if self.stop:
            return None
        try:
            *sticks, ds, dirn, launch, land = map(self.axis, self.channels)
        except OSError as e:
            print(f"lost the radio: {e}")
            return None
        return Radio(tuple(sticks), round(ds) + 1, round(dirn), launch > 0.5, land > 0.5)


class SerialRadio(Joystick):
    """The same radio as a USB serial port, with radio/SCRIPTS/FUNCTIONS/dsoar.lua running on it. It sends CH1-8 as
    text lines at about 20 Hz, slower than a joystick, but it can also play sounds."""

    def __init__(self, channels, path: str):
        self.check(channels)
        self.channels, self.path, self.stop = channels, path, False
        self.port = serial.Serial(path, 115200, timeout=0, write_timeout=0.1)
        self.buf, self.ch, self.t = b"?", None, time.monotonic()  # "?": skip the first line, it can be cut off
        while self.ch is None:
            time.sleep(0.05)
            try:
                self.poll()
            except OSError as e:
                raise SystemExit(f"{path}: {e}. Check on the radio that the dsoar script runs and USB-VCP is set to "
                                 "LUA (see README)") from None

    def poll(self) -> None:
        while data := self.port.read(4096):  # all of it: a backlog builds up while PicaSim loads
            *lines, self.buf = (self.buf + data).split(b"\n")
            for ln in lines:
                if re.fullmatch(rb"(-?\d{1,4},){7}-?\d{1,4}", ln):
                    self.ch, self.t = [int(x) / 1024 for x in ln.split(b",")], time.monotonic()
        if time.monotonic() - self.t > 2.0:
            raise OSError("no stick positions received")

    def axis(self, ch: int) -> float:
        return math.copysign(1, ch) * self.ch[abs(ch) - 1]

    def say(self, *sounds: str) -> None:
        try:
            self.port.write("".join(f"{s}.wav\n" for s in sounds).encode())
        except OSError as e:  # read() ends the session if the radio is gone
            print(f"call-out failed: {e}")

    def read(self) -> Radio | None:
        try:
            self.poll()
        except OSError as e:
            print(f"lost the radio: {e}")
            return None
        return super().read()


def open_radio(channels, path: str | None = None) -> Joystick:
    """Joystick or serial port, whichever USB mode was chosen on the radio."""
    ports = [path] if path else [p for p in sorted(map(str, Path("/dev/serial/by-id").glob("*"))) if RADIO.search(p)]
    ports = [p for p in ports if "/input/" not in p]
    return SerialRadio(channels, ports[0]) if ports else Joystick(channels, path)


# --- call-outs ---------------------------------------------------------------------------------------
# Sound files under /SOUNDS/<language>/ on the radio, all from the standard EdgeTX voice packs; the comments say what
# is heard. For your own words, put WAV files there and change the names.
STATE_CALLS = {
    "STANDBY": ("manual",),
    "ENTRY": ("active",),
    "LOOP": ("SCRIPTS/YAAPU/circle",),  # circle flight mode
    "EXIT": ("deact",),  # deactivated
    "ABORT": ("danger",),
    "RIDGE": ("SCRIPTS/INAV/soarng",),  # soaring
    "LAND": ("landin",),  # landing
    "SEEK": ("auto",),
}
REASON_CALLS = {  # the last part of the state machine's reason
    "terrain": ("SCRIPTS/YAAPU/minalt",),  # low altitude alert
    "low": ("tolow",),  # too low
    "high": ("tohigh",),  # too high
    "slow": ("low", "speed"),
    "vne": ("high", "speed"),
    "energy reserve": ("low", "power"),
    "energy falling": ("low", "power"),
    "path error": ("SCRIPTS/INAV/lost",),
    "capture timeout": ("SCRIPTS/INAV/lost",),
    "take over": ("warnng", "manual"),  # warning, manual
}


def reason_call(reason: str) -> tuple:
    return REASON_CALLS.get(reason.split(": ")[-1].split(",")[0], ())


# --- run ---------------------------------------------------------------------------------------------
def run(link: Link, site: Site, params: dict, T: float = 120.0, h_engage: float = 40.0,
        csv_path: Path | None = None, log=lambda s: None, gain: float = 1.0, rc=None) -> Result:
    """Fly for T seconds with `Pilot`, or with a person on `rc` (its read() gives a Radio, or None to finish)."""
    if rc is None:
        params = {"RIDGE": 0, **params}  # `Pilot` does the slope soaring, or with RIDGE = 1 only the climb after launch
    lua = LuaHost()
    Fsm = lua.require("ds/fsm")
    lua_site = lua.require("ds/site").new(lua.table(site.table()), lua.vec([0, 0, 0]))
    fsm = Fsm.new(lua.table(params), lua_site)
    pilot = Pilot(lua, site, fsm.P.VC, h_engage, fsm.P.DIRN)
    pilot.straight = fsm.P.RIDGE > 0
    est, rates = Estimator(), RateLoop(gain)
    rows, transitions, loops, err = [], [], [], []
    t, state, n_loop, sw, crashed = 0.0, 0, 0, 1, False
    reason, idle, radio, skip = None, 0.0, Radio(launch=True), math.inf  # skip: frames to ignore, all of them before the first launch
    auto, nag = False, 0.0  # auto: launched with the main switch up, flies itself until it soars; nag: time of the last reminder
    link.frame()
    if rc:
        link.send("reset", "pause")
        link.sock.settimeout(0.05)  # no telemetry while paused, but keep reading the radio
        log("ready: flip the launch switch to throw the glider (Ctrl-C to finish)")
    else:
        link.send("reset")
        link.frame()  # telemetry from before the relaunch
        log(f"flying: climbing to {h_engage:.0f} m, then DS (nothing more is printed until it engages)")
    while t < T:
        if rc:
            was, radio = radio, rc.read()
            if radio is None:
                break
            if radio.launch and not was.launch:
                link.send("reset", "unpause")
                est, rates, fsm = Estimator(), RateLoop(gain), Fsm.new(lua.table(params), lua_site)
                auto = radio.ds > 0 and fsm.P.RIDGE > 0
                fsm.latched = True  # a DS switch left on must go low first, unless `auto` does that
                reason, nag = None, t
                state, n_loop, sw, crashed, skip, air_t = 0, 0, 2, False, 3, t
                log(f"t={t:6.1f} launched: " + ("AUTO, climbing out to soar" if auto else "MANUAL, you fly"))
                rc.say("fm-lch", "auto" if auto else "manual")  # flight mode launch
        try:
            batch = link.frame()
        except (TimeoutError, ConnectionError) as e:
            if rc is None:
                raise
            if isinstance(e, TimeoutError):
                continue
            log("PicaSim closed")
            break
        if rc and skip:
            skip -= 1
            idle = idle + len(batch) * DT if skip == math.inf else 0.0
            if idle > 2.0 > idle - len(batch) * DT:  # started with PicaSim's own buttons
                log("DS is off: this flight was not started with the launch switch. Flip it to relaunch; if nothing "
                    "happens, check that the radio sends it (CH7 by default)")
            link.sticks(radio.sticks)
            continue
        dt = len(batch) * DT
        t += dt
        s = batch[-1]
        w, f = est.update(batch)
        p, tas, q = s.p - site.crest, float(np.linalg.norm(s.va)), quat_from_dcm(s.R)
        if (rc or t > 1.0) and s.agl < 0.3:
            if not crashed:
                log(f"t={t:6.1f} hit the ground")
            crashed = True
            if rc is None:
                break
        if rc:
            if s.agl > 1.0:
                air_t = t
            elif t - air_t > 2.0:  # before PicaSim relaunches it by itself
                link.send("pause")
                skip = math.inf
                log(f"t={t:6.1f} down: flip the launch switch to fly again")
                rc.say("SCRIPTS/YAAPU/landing")  # landing complete
        inputs = {"stick": False}
        if rc:
            w_pilot = np.zeros(3)
            sw, sw_was = 0 if s.agl < 0.3 else radio.ds, sw
            # stick override as in ds_soar.lua, at the DS_STICK default
            inputs = {"stick": max(map(abs, radio.sticks[:2])) > 0.5, "dirn": radio.dirn, "land": radio.land}
            if auto and state == 0:
                if inputs["stick"] or sw == 0:
                    auto = False
                    fsm.latched, nag = True, t
                    log(f"t={t:6.1f} MANUAL, you fly ({'stick' if inputs['stick'] else 'crashed' if crashed else 'switch'})")
                    rc.say("manual")
                else:
                    w_pilot, _ = pilot.update(p, s.va, q, tas, f, float(np.hypot(*(s.v - s.va)[:2])))
                    sw = 0 if sw_was else 1  # off and on again until ridge soaring takes over
            elif auto:  # soar up before asking for DS
                auto = -p[2] < min(h_engage, 0.85 * fsm.P.RDG_H)
                sw = min(sw, 1) if auto else sw
            elif state == 0 and sw > 0 and t - nag > 8.0:
                nag = t
                log(f"t={t:6.1f} still MANUAL, you fly: " + ("set the main switch low, then up again" if fsm.latched else "takes over when ready")
                    + (f" ({reason})" if reason else ""))
                rc.say("warnng", "manual")
        else:
            w_pilot, ready = pilot.update(p, s.va, q, tas, f, float(np.hypot(*(s.v - s.va)[:2])))
            if params["RIDGE"]:
                if state == 0:
                    sw = 0 if sw else 1  # off and on again until ridge soaring takes over
                elif -p[2] > h_engage:
                    sw = 2
            elif state == 0:
                sw = 2 if ready else 1  # back to mid between engagements, which also clears the latch
        out = fsm.update(fsm, lua.table({
            "t": t, "p": lua.vec(p), "v": lua.vec(s.v), "q": lua.quat(q), "f_body": lua.vec(f), "tas": tas,
            "sw": sw, **inputs, "ekf_ok": True, "gps_ok": True, "rc_ok": True, "mode_ok": True,
            "fence_ok": True, "overrun": False}))
        if int(out.state) != state:
            takes_over = rc and state == 0 and not auto  # until now you flew
            state = int(out.state)
            transitions.append((t, Fsm.NAMES[state], out.reason))
            log(f"t={t:6.1f} {'MANUAL off: ' if takes_over else ''}{Fsm.NAMES[state]} ({out.reason}) h={-p[2]:.0f} m tas={tas:.0f} m/s")
            if state == 0:
                auto, nag = False, t
            if rc:
                if takes_over and Fsm.NAMES[state] != "SEEK":  # which says it itself
                    rc.say("auto")
                rc.say(*STATE_CALLS[Fsm.NAMES[state]], *(reason_call(out.reason) if out.reason != reason else ()))
            if state == 1:
                n_loop = 0
                log(f"t={t:6.1f} turning {'clockwise' if fsm.L.dirn >= 0 else 'counter-clockwise'}")
                if rc:
                    rc.say("right" if fsm.L.dirn >= 0 else "left")
        elif rc and out.reason != reason and not (auto and state == 0):  # refused, waiting, holding
            log(f"t={t:6.1f} {Fsm.NAMES[state]}: {out.reason} h={-p[2]:.0f} m tas={tas:.0f} m/s")
            if out.reason and "waiting" not in out.reason:
                rc.say(*(("disabl",) if "not ready" in out.reason else ()), *reason_call(out.reason))
        reason = out.reason
        if fsm.last_loop is not None and int(fsm.last_loop.n) != n_loop and state == 2:
            n_loop = int(fsm.last_loop.n)
            loops.append({**LuaHost.to_dict(fsm.last_loop), "t": t})
        w_cmd = np.radians([out.p, out.q, out.r]) if out.engage else w_pilot
        if rc and not out.engage and not auto:
            u = np.clip(radio.sticks, -1, 1)
            rates.i = np.zeros(3)
        else:
            u = rates.update(np.clip(w_cmd, -5, 5), w, tas, dt)
        link.sticks(u)
        lg = LuaHost.to_dict(out.log)
        if state == 2 and "er" in lg:
            err.append((lg["er"] ** 2 + lg["en"] ** 2) / lg["R"] ** 2)
        wind = s.v - s.va
        rows.append({
            "t": t, "state": state, "sw": sw, "x": p[0], "y": p[1], "h": -p[2], "s": float(p @ pilot.lee), "tas": tas,
            "gs": float(np.linalg.norm(s.v)), "n": -f[2] / G, "clear": s.agl, "wind": float(np.hypot(*wind[:2])),
            "wind_n": wind[0], "wind_e": wind[1], "wind_d": wind[2],
            **{k: lg.get(k, math.nan) for k in ("th", "er", "en", "R", "ncmd")},
            **dict(zip(("p_cmd", "q_cmd", "r_cmd"), np.degrees(w_cmd))),
            **dict(zip(("p", "q", "r"), np.degrees(w))), **dict(zip(("ail", "ele", "rud"), u)),
            **dict(zip(("vn", "ve", "vd"), s.v)), **dict(zip(("q1", "q2", "q3", "q4"), q)),
            "f_drag": float(-(s.R @ f) @ s.va / tas), "f_lift": float(np.linalg.norm(np.cross(s.R @ f, s.va / tas))),
        })
    try:
        link.sticks((0, 0, 0))
    except ConnectionError:  # PicaSim was closed
        pass
    if csv_path and rows:
        csv_path.parent.mkdir(parents=True, exist_ok=True)
        with open(csv_path, "w", newline="") as fh:
            wr = csv.DictWriter(fh, fieldnames=list(rows[0]))
            wr.writeheader()
            wr.writerows(rows)
    ds = [r for r in rows if r["state"]]
    return Result(rows, transitions, loops, crashed, min((r["clear"] for r in ds), default=math.nan),
                  max((r["n"] for r in ds), default=0.0), math.sqrt(np.mean(err)) if err else math.nan)


def wobble(rows: list) -> dict:
    """RMS body rates (deg/s) above ~1 Hz while looping: the loop itself is slower than that."""
    t = np.array([r["t"] for r in rows])
    ts = np.arange(t[0], t[-1], 0.01)
    on = np.interp(ts, t, [r["state"] == 2 for r in rows]) > 0.99
    k = np.hanning(83) / np.hanning(83).sum()
    if len(ts) < len(k) or not on.any():
        return {}
    x = {a: np.interp(ts, t, [r[a] for r in rows]) for a in "pqr"}
    return {a: float((y - np.convolve(y, k, "same"))[on].std()) for a, y in x.items()}


def main(argv=None):
    ap = argparse.ArgumentParser(description=__doc__, formatter_class=argparse.RawDescriptionHelpFormatter)
    ap.add_argument("--data", type=Path, required=True, help="PicaSim data directory (holds SystemSettings/)")
    ap.add_argument("--scenery", default="MountainsDynamicSoaring3D", help="must match the scenery PicaSim is running")
    ap.add_argument("--host", default="127.0.0.1")
    ap.add_argument("--wait", type=float, default=120.0, help="seconds to wait for PicaSim to finish loading")
    ap.add_argument("--T", type=float, help="flight time, s (default: 120, or until Ctrl-C with --rc)")
    ap.add_argument("--rc", action="store_true", help="launch and fly by hand with an RC transmitter on USB")
    ap.add_argument("--joystick", help="with --rc: device path, joystick or serial port (default: the EdgeTX radio in "
                    "/dev/input/by-id or /dev/serial/by-id)")
    ap.add_argument("--channels", default="1,2,4,5,6,7,8", help="with --rc: aileron, elevator, rudder, DS switch, "
                    "direction switch, launch switch, LAND switch; negative = reversed; write --channels=-1,... (default: %(default)s)")
    ap.add_argument("--land", default="-40,0", help="landing point for the LAND switch: m downwind of the crest, m along "
                    "it; write --land=-40,0 (default: %(default)s)")
    ap.add_argument("--plane", default="Jart", help=f"aircraft PicaSim is running; known: {', '.join(AIRCRAFT)}")
    ap.add_argument("--vc", type=float, help="best-glide speed (default: from --plane)")
    ap.add_argument("--ld", type=float, help="best L/D (default: from --plane)")
    ap.add_argument("--gain", type=float, help="rate-loop gain scale (default: from --plane)")
    ap.add_argument("--h-engage", type=float, help="height above the crest to engage at, m (default: from --site, or 40, or 20 with --rc)")
    ap.add_argument("--site", type=Path, help="sites/<name>.toml with the tuning for this scenery (--set wins)")
    ap.add_argument("--set", nargs="*", default=[], help="DS params, e.g. TILT=40 ZOFS=2")
    ap.add_argument("--csv", type=Path, default=Path("out/picasim.csv"))
    a = ap.parse_args(argv)
    if a.plane not in AIRCRAFT and None in (a.vc, a.ld):
        ap.error(f"unknown plane {a.plane}: give --vc and --ld")
    vc, ld, gain = (d if x is None else x for x, d in zip((a.vc, a.ld, a.gain), AIRCRAFT.get(a.plane, (0, 0, 1))))
    tuning = tomllib.loads(a.site.read_text()) if a.site else {}
    h_engage = a.h_engage if a.h_engage is not None else tuning.get("h_engage", 20.0 if a.rc else 40.0)
    params = {"VC": vc, "LDMAX": ld, "VMIN_X": 0.875 * vc} | tuning.get("params", {}) | {k.upper(): float(v) for k, v in (kv.split("=") for kv in a.set)}
    rc = open_radio([int(c) for c in a.channels.split(",")], a.joystick) if a.rc else None
    T = a.T if a.T is not None else math.inf if rc else 120.0
    if rc:
        print(f"radio: {rc.path}")
    site = load_site(a.data, a.scenery)
    site.land = tuple(map(float, a.land.split(",")))
    print(f"site: lee_az {site.lee_az:.0f} deg, wind {site.wind:.0f} m/s from {site.dir_from:.0f} deg")
    link = Link(a.host, wait=a.wait)
    if rc:  # finish the loop and still write the CSV
        signal.signal(signal.SIGINT, lambda *_: setattr(rc, "stop", True))
    try:
        res = run(link, site, params, T, h_engage, a.csv, log=lambda s: print(s, flush=True), gain=gain, rc=rc)
    finally:
        link.close()
    print(res.summary())
    if res.rows:
        print("wobble (RMS above ~1 Hz, deg/s): " + " ".join(f"{k}={x:.1f}" for k, x in wobble(res.rows).items()))
    print(f"csv: {a.csv}")


if __name__ == "__main__":
    main()
