"""Visual feedback for closed-loop runs: a summary figure and an animated replay (needs `dsoar[viz]`).

Both draw the ridge from the run's `RidgeWind` (terrain, shear layer, cross-ridge wind) under the track
from `Result.rows`. 3D axes are East, North, height so the view reads like a map.
"""

from __future__ import annotations

from pathlib import Path

import numpy as np

from .closedloop import Result
from .windfield import RidgeWind

STATES = ["STANDBY", "ENTRY", "LOOP", "EXIT", "ABORT", "RIDGE", "LAND", "SEEK"]  # fsm.lua M.NAMES
STATE_COLORS = ["#bbbbbb", "#f2c14e", "#7fc8a9", "#5b8def", "#e4572e", "#c9b6e4", "#d9a066", "#e58fb1"]


def _plt():
    try:
        import matplotlib.pyplot as plt
    except ImportError as e:  # pragma: no cover
        raise ImportError("visual feedback needs matplotlib: install dsoar[viz] (uv sync --extra viz)") from e
    return plt


def _cols(res: Result) -> dict:
    return {k: np.array([r[k] for r in res.rows], dtype=float) for k in res.rows[0]}


def _extent(c: dict, pad: float = 30.0) -> tuple[float, float, float, float]:
    """(s_lo, s_hi, h_lo, h_hi) covering the track."""
    return c["s"].min() - pad, c["s"].max() + pad, c["h"].min() - pad, max(c["h"].max() + pad, 20.0)


def _ridge_section(ax, wf: RidgeWind, s_lo: float, s_hi: float, h_lo: float, h_hi: float):
    """Cross-ridge wind speed, terrain and shear layer in the (s, h) plane. Returns the contour set."""
    s = np.linspace(s_lo, s_hi, 160)
    ground = wf.terrain_h(s)
    h_lo = max(h_lo, ground.min())
    h = np.linspace(h_lo, h_hi, 120)
    S, H = np.meshgrid(s, h)
    lu = wf.lee_unit()
    pts = np.stack([S * lu[0], S * lu[1], -H], axis=-1)
    w = wf.wind(pts)
    u = w[..., 0] * lu[0] + w[..., 1] * lu[1]  # component toward the lee
    u = np.where(H >= wf.terrain_h(S), u, np.nan)
    cs = ax.contourf(S, H, u, levels=20, cmap="Blues", alpha=0.6)
    zs, delta = wf.layer(s)
    ax.fill_between(s, zs - delta / 2, zs + delta / 2, color="tab:purple", alpha=0.25, label="shear layer")
    ax.plot(s, zs, color="tab:purple", lw=1, ls="--")
    ax.fill_between(s, ground.min() - 5, ground, color="#8a7356")
    ax.set_xlim(s_lo, s_hi)
    ax.set_ylim(h_lo, h_hi)
    ax.set_xlabel("s downwind of crest [m]")
    ax.set_ylabel("h above crest [m]")
    return cs


def _terrain3d(ax, wf: RidgeWind, c: dict, s_lo: float, s_hi: float):
    lu = wf.lee_unit()
    along = -c["x"] * lu[1] + c["y"] * lu[0]  # crest-parallel coordinate
    a = np.linspace(along.min() - 30, along.max() + 30, 30)
    s = np.linspace(s_lo, s_hi, 40)
    S, A = np.meshgrid(s, a)
    N = S * lu[0] - A * lu[1]
    E = S * lu[1] + A * lu[0]
    ax.plot_surface(E, N, wf.terrain_h(S), color="#8a7356", alpha=0.35, linewidth=0)
    ax.set_xlabel("E [m]")
    ax.set_ylabel("N [m]")
    ax.set_zlabel("h [m]")


def _state_spans(ax, c: dict):
    t, st = c["t"], c["state"].astype(int)
    edges = np.flatnonzero(np.diff(st)) + 1
    starts = np.r_[0, edges]
    ends = np.r_[edges, len(t) - 1]
    seen = set()
    for i0, i1 in zip(starts, ends):
        k = st[i0]
        ax.axvspan(t[i0], t[i1], color=STATE_COLORS[k], alpha=0.2, lw=0,
                   label=None if k in seen else STATES[k])
        seen.add(k)


def plot(res: Result, wf: RidgeWind, path: str | Path | None = None, show: bool = False,
         nmax: float | None = None):
    """Summary figure: 3D track, ridge cross-section, airspeed/load and clearance time series."""
    plt = _plt()
    c = _cols(res)
    s_lo, s_hi, h_lo, h_hi = _extent(c)
    vmin, vmax = c["tas"].min(), c["tas"].max()

    fig = plt.figure(figsize=(15, 10))
    fig.suptitle(res.summary().splitlines()[0], fontsize=10)

    ax3 = fig.add_subplot(2, 2, 1, projection="3d")
    _terrain3d(ax3, wf, c, s_lo, s_hi)
    sc = ax3.scatter(c["y"], c["x"], c["h"], c=c["tas"], cmap="plasma", s=2, vmin=vmin, vmax=vmax)
    ax3.set_title("track (colour = TAS)")
    fig.colorbar(sc, ax=ax3, shrink=0.6, pad=0.12, label="TAS [m/s]")

    axs = fig.add_subplot(2, 2, 2)
    cs = _ridge_section(axs, wf, s_lo, s_hi, h_lo, h_hi)
    axs.scatter(c["s"], c["h"], c=c["tas"], cmap="plasma", s=2, vmin=vmin, vmax=vmax)
    axs.set_title("cross-section (fill = wind toward lee)")
    axs.legend(loc="upper right", fontsize=8)
    fig.colorbar(cs, ax=axs, label="u [m/s]")

    axv = fig.add_subplot(2, 2, 3)
    _state_spans(axv, c)
    axv.plot(c["t"], c["tas"], label="TAS")
    axv.plot(c["t"], c["gs"], label="GS", alpha=0.7)
    if res.loops:
        axv.plot([lp["t"] for lp in res.loops], [lp["v"] for lp in res.loops], "k^", ms=5, label="loop V")
    axv.set_ylabel("speed [m/s]")
    axn = axv.twinx()
    axn.plot(c["t"], c["n"], color="tab:red", lw=0.8, label="n")
    if nmax is not None:
        axn.axhline(nmax, color="tab:red", ls=":", lw=1)
    axn.set_ylabel("load factor n [g]", color="tab:red")
    axv.set_xlabel("t [s]")
    axv.legend(loc="upper left", fontsize=8, ncol=3)

    axc = fig.add_subplot(2, 2, 4, sharex=axv)
    _state_spans(axc, c)
    axc.plot(c["t"], c["clear"], color="#8a7356")
    axc.axhline(0, color="k", lw=1)
    axc.set_ylabel("clearance above ground [m]")
    axc.set_xlabel("t [s]")
    for t, name, why in res.transitions:
        axc.annotate(f"{name}\n{why}", (t, 0), xytext=(2, 4), textcoords="offset points", fontsize=7,
                     rotation=90, va="bottom")

    fig.tight_layout()
    if path:
        Path(path).parent.mkdir(parents=True, exist_ok=True)
        fig.savefig(path, dpi=120)
    if show:
        plt.show()
    else:
        plt.close(fig)
    return fig


def animate(res: Result, wf: RidgeWind, path: str | Path | None = None, fps: int = 25, speed: float = 1.0,
            trail_s: float = 3.0):
    """Replay: glider marker and recent trail in the cross-section and 3D view, with a live readout."""
    plt = _plt()
    from matplotlib.animation import FFMpegWriter, FuncAnimation, PillowWriter

    c = _cols(res)
    s_lo, s_hi, h_lo, h_hi = _extent(c)
    dt = c["t"][1] - c["t"][0] if len(c["t"]) > 1 else 1.0
    step = max(1, round(speed / (fps * dt)))
    frames = range(0, len(c["t"]), step)
    trail = max(1, round(trail_s / dt))

    fig = plt.figure(figsize=(14, 6))
    ax3 = fig.add_subplot(1, 2, 1, projection="3d")
    _terrain3d(ax3, wf, c, s_lo, s_hi)
    ax3.plot(c["y"], c["x"], c["h"], color="0.6", lw=0.5, alpha=0.5)
    (tr3,) = ax3.plot([], [], [], color="tab:orange", lw=2)
    (pt3,) = ax3.plot([], [], [], "o", color="tab:red")
    axs = fig.add_subplot(1, 2, 2)
    _ridge_section(axs, wf, s_lo, s_hi, h_lo, h_hi)
    axs.plot(c["s"], c["h"], color="0.5", lw=0.5, alpha=0.5)
    (trs,) = axs.plot([], [], color="tab:orange", lw=2)
    (pts,) = axs.plot([], [], "o", color="tab:red")
    txt = axs.text(0.02, 0.97, "", transform=axs.transAxes, va="top", family="monospace", fontsize=9,
                   bbox={"facecolor": "white", "alpha": 0.8})
    fig.tight_layout()

    def update(i):
        j = slice(max(0, i - trail), i + 1)
        tr3.set_data_3d(c["y"][j], c["x"][j], c["h"][j])
        pt3.set_data_3d(c["y"][i:i + 1], c["x"][i:i + 1], c["h"][i:i + 1])
        trs.set_data(c["s"][j], c["h"][j])
        pts.set_data(c["s"][i:i + 1], c["h"][i:i + 1])
        txt.set_text(f"t={c['t'][i]:6.2f} s  {STATES[int(c['state'][i])]}\n"
                     f"TAS={c['tas'][i]:5.1f} m/s  n={c['n'][i]:4.1f} g\n"
                     f"clear={c['clear'][i]:5.1f} m")
        return tr3, pt3, trs, pts, txt

    anim = FuncAnimation(fig, update, frames=frames, interval=1000 / fps, blit=False)
    if path:
        path = Path(path)
        path.parent.mkdir(parents=True, exist_ok=True)
        writer = PillowWriter(fps=fps) if path.suffix.lower() == ".gif" else FFMpegWriter(fps=fps)
        anim.save(path, writer=writer, dpi=80)
        plt.close(fig)
    else:
        plt.show()
    return anim
