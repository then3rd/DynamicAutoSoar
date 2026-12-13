"""dsoar-plan: loop sizing table for an airframe over a range of winds."""

from __future__ import annotations

import argparse

from . import rayleigh as r
from .sizing import operating_point


def main(argv: list[str] | None = None) -> None:
    ap = argparse.ArgumentParser(description=__doc__)
    ap.add_argument("--vc", type=float, default=16.0, help="cruise (max L/D) airspeed, m/s")
    ap.add_argument("--ld", type=float, default=20.0, help="(L/D)max")
    ap.add_argument("--nmax", type=float, default=12.0, help="load-factor limit, g")
    ap.add_argument("--tmin", type=float, default=0.0, help="shortest flyable loop period, s")
    ap.add_argument("--derate", type=float, default=0.8, help="usable fraction of wind (finite shear layer)")
    ap.add_argument("--wind", type=float, nargs="+", default=[6, 8, 10, 12, 15, 20], help="winds, m/s")
    a = ap.parse_args(argv)

    print(f"Vc={a.vc} m/s  L/D={a.ld}  n_max={a.nmax} g  derate={a.derate}  d_opt={r.d_opt(a.vc):.0f} m")
    print(f"{'W m/s':>6} {'V m/s':>6} {'V mph':>6} {'V/W':>5} {'t s':>5} {'R m':>6} {'n g':>5} "
          f"{'bank':>5}  limit")
    for w in a.wind:
        try:
            op = operating_point(w, a.vc, a.ld, a.nmax, a.tmin, a.derate)
        except ValueError as e:
            print(f"{w:6.1f}  -- {e}")
            continue
        print(f"{w:6.1f} {op.v:6.1f} {op.v / r.MPH:6.0f} {op.v / w:5.1f} {op.t:5.2f} {op.radius:6.1f} "
              f"{op.load:5.1f} {op.bank_deg:5.1f}  {op.limited_by}")


if __name__ == "__main__":
    main()
