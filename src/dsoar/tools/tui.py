"""Terminal UI to launch and watch the sims: PicaSim (one plane or the fleet), closed loop, ArduPilot SITL.

It only builds the commands that the justfile runs; the scripts in tools/ do the work. Needs the tui extra.
"""

from __future__ import annotations

import asyncio
import os
import re
import signal
import subprocess
import time
from pathlib import Path
from typing import NamedTuple

from rich.text import Text
from textual.app import App, ComposeResult
from textual.containers import Horizontal
from textual.widgets import (
    Button,
    Checkbox,
    DataTable,
    Footer,
    Input,
    Label,
    RichLog,
    Select,
    SelectionList,
    TabbedContent,
    TabPane,
)

from dsoar.sim.picasim import AIRCRAFT

ROOT = Path(__file__).resolve().parents[3]

# target -> title, number fields (name, label, default), checkboxes (name, label). T may be blank: the tool's default.
PICA = [("W", "Wind m/s", "11"), ("TURB", "Turbulence", "1"), ("GUST", "Gust", "0"), ("T", "Time s", "")]
FORMS = {
    "picasim": ("PicaSim", PICA, [("HEADLESS", "Headless"), ("rc", "RC transmitter")]),
    "fleet": ("Fleet", PICA, [("HEADLESS", "Headless")]),
    "sim": ("Closed loop", [("W", "Wind m/s", "10"), ("gust", "Gust", "0"), ("noise", "Noise", "0"),
                            ("T", "Time s", "")], [("plot", "Plot and replay")]),
    "sitl": ("SITL", [("W", "Wind m/s", "10")], [("HEADLESS", "Headless (no MAVProxy)")]),
}
COLUMNS = ("status", "loops", "crashed", "peak g", "wobble p/q/r")


class Command(NamedTuple):
    argv: list[str]
    env: dict[str, str]


def _time(v: dict) -> list[str]:
    return ["--T", v["T"]] if v["T"] else []


def picasim(v: dict, plane: str, csv: str | None = None) -> Command:
    site = {"SCENERY": v["site"]} if v.get("site") else {}
    return Command(["tools/run_picasim.sh", *(["--csv", csv] if csv else []), *_time(v), *(["--rc"] if v.get("rc") else [])],
                   {"PLANE": plane, "HEADLESS": "1" if v["HEADLESS"] else "", **{k: v[k] for k in ("W", "TURB", "GUST")}, **site})


def closed_loop(v: dict) -> Command:
    extra, plot = (["--extra", "viz"], ["--plot", "--animate", "out/ds.gif"]) if v["plot"] else ([], [])
    return Command(["uv", "run", *extra, "dsoar-sim", "--W", v["W"], "--gust", v["gust"], "--noise", v["noise"],
                    *_time(v), *plot], {})


def sitl(v: dict) -> Command:
    return Command(["tools/run_sitl.sh"], {"W": v["W"], "HEADLESS": "1" if v["HEADLESS"] else ""})


def parse_result(line: str) -> dict[str, str]:
    """Table cells from one line of dsoar-picasim's closing summary, {} for any other line."""
    if m := re.match(r"loops=(\S+) crashed=(\S+) .*peak_n=(\S+) g", line):
        return {"loops": m[1], "crashed": "yes" if m[2] == "True" else "no", "peak g": m[3]}
    if m := re.match(r"wobble .*: p=(\S+) q=(\S+) r=(\S+)", line):
        return {"wobble p/q/r": "/".join(m.groups())}
    return {}


class Launcher(App):
    TITLE = "dsoar"
    CSS = """
    TabbedContent, TabPane, .row { height: auto; }
    TabPane { padding: 0 1; }
    .row { margin-bottom: 1; }
    .row Label { margin-right: 1; }
    .row Input { width: 9; margin-right: 2; }
    .row Select { width: 16; margin-right: 2; }
    .row Checkbox { margin-right: 2; }
    #planes { width: 20; height: 10; border: none; }
    #results { width: 1fr; height: 10; }
    #buttons { height: 1; margin: 0 1; }
    #buttons Button { margin-right: 2; }
    #status { width: 1fr; }
    #output { height: 1fr; min-height: 4; border-top: solid $primary; }
    """
    BINDINGS = (("ctrl+r", "launch", "Launch"), ("ctrl+s", "stop", "Stop"), ("ctrl+q", "quit", "Quit"))

    proc: asyncio.subprocess.Process | None = None
    busy = stopping = quitting = False
    interrupted_at = 0.0

    def compose(self) -> ComposeResult:
        with TabbedContent():
            for target, (title, numbers, checks) in FORMS.items():
                with TabPane(title, id=target):
                    with Horizontal(classes="row"):
                        for name, label, default in numbers:
                            yield Label(label)
                            yield Input(default, id=f"{target}-{name}", type="number", compact=True,
                                        placeholder="default" if name == "T" else "")
                    with Horizontal(classes="row"):
                        if target == "picasim":
                            yield Label("Plane")
                            yield Select.from_values(AIRCRAFT, value="Jart", allow_blank=False, id="plane", compact=True)
                        if target in ("picasim", "fleet"):
                            places = sorted(p.stem for p in (ROOT / "sites").glob("*.toml"))
                            yield Label("Site")
                            yield Select([("stock", ""), *((p, p) for p in places)], value="", allow_blank=False,
                                         id=f"{target}-site", compact=True)
                        for name, label in checks:
                            yield Checkbox(label, id=f"{target}-{name}", compact=True)
                    if target == "fleet":
                        with Horizontal(classes="row"):
                            yield SelectionList(*((p, p, True) for p in AIRCRAFT), id="planes", compact=True)
                            yield DataTable(id="results", cursor_type="none")
        with Horizontal(id="buttons"):
            yield Button("Launch", id="launch", variant="success", compact=True)
            yield Button("Stop", id="stop", variant="error", compact=True, disabled=True)
            yield Label("ready", id="status")
        yield RichLog(id="output", wrap=True, max_lines=5000)
        yield Footer()

    def on_mount(self) -> None:
        table = self.query_one(DataTable)
        table.add_column("plane", key="plane")
        for c in COLUMNS:
            table.add_column(c, key=c)
        for p in AIRCRAFT:
            table.add_row(p, *[""] * len(COLUMNS), key=p)
        # a closed terminal must not leave PicaSim running: it is in its own session
        for sig in (signal.SIGHUP, signal.SIGTERM):
            asyncio.get_running_loop().add_signal_handler(sig, self.request_quit)

    # --- form ---
    def values(self, target: str) -> dict | None:
        """The form's values, or None (with the bad field focused) if a number is wrong."""
        _, numbers, checks = FORMS[target]
        v = {name: self.query_one(f"#{target}-{name}", Checkbox).value for name, _ in checks}
        if target in ("picasim", "fleet"):
            v["site"] = self.query_one(f"#{target}-site", Select).value
        for name, label, _ in numbers:
            box = self.query_one(f"#{target}-{name}", Input)
            v[name] = box.value.strip()
            if name == "T" and not v[name]:
                continue
            try:
                x = float(v[name])
                ok = x > 0 if name == "T" else x >= 0
            except ValueError:
                ok = False
            if not ok:
                self.notify(f"{label}: needs a {'positive' if name == 'T' else 'non-negative'} number", severity="error")
                box.focus()
                return None
        return v

    # --- actions ---
    def on_button_pressed(self, event: Button.Pressed) -> None:
        self.action_launch() if event.button.id == "launch" else self.action_stop()

    def action_launch(self) -> None:
        target = self.query_one(TabbedContent).active
        if self.busy or (v := self.values(target)) is None:
            return
        if target == "fleet":
            on = self.query_one(SelectionList).selected
            planes = [p for p in AIRCRAFT if p in on]
            if not planes:
                self.notify("Select at least one plane", severity="error")
                return
            job = self.fly_fleet(v, planes)
        elif target == "sitl" and not v["HEADLESS"]:
            self.hand_over(sitl(v))
            return
        else:
            job = self.execute(picasim(v, self.query_one("#plane", Select).value) if target == "picasim"
                               else closed_loop(v) if target == "sim" else sitl(v))
        self.query_one(RichLog).clear()
        self.set_busy(True, f"running: {FORMS[target][0]}")
        self.run_worker(self.supervise(job))

    def action_stop(self) -> None:
        if self.busy:
            self.stopping = True
            self.query_one("#status", Label).update("stopping...")
            self.interrupt()

    def interrupt(self) -> None:
        # Ctrl-C for the whole group, so the scripts clean up. Not more often: a second one can cut the cleanup short
        if self.proc and self.proc.returncode is None and time.monotonic() - self.interrupted_at > 10:
            self.interrupted_at = time.monotonic()
            os.killpg(self.proc.pid, signal.SIGINT)

    async def action_quit(self) -> None:
        self.request_quit()

    def request_quit(self) -> None:
        self.quitting = True
        if self.busy:
            self.action_stop()  # supervise() exits once the run has cleaned up
        else:
            self.exit()

    # --- runs ---
    def set_busy(self, busy: bool, status: str) -> None:
        self.busy = busy
        self.query_one("#launch", Button).disabled = busy
        self.query_one("#stop", Button).disabled = not busy
        self.query_one("#status", Label).update(status)

    async def supervise(self, job) -> None:
        self.stopping, status = False, "failed"
        try:
            code = await job
            status = "stopped" if self.stopping else "finished" if code == 0 else f"failed (exit code {code})"
        except OSError as e:
            self.query_one(RichLog).write(str(e))
        finally:
            self.set_busy(False, status)
        if self.quitting:
            self.exit()

    async def execute(self, cmd: Command, on_line=lambda s: None) -> int:
        out = self.query_one(RichLog)
        out.write(Text(" ".join(["$", *(f"{k}={v}" for k, v in cmd.env.items() if v), *cmd.argv]), style="bold"))
        self.interrupted_at = -10.0
        self.proc = await asyncio.create_subprocess_exec(
            *cmd.argv, cwd=ROOT, env={**os.environ, "PYTHONUNBUFFERED": "1", **cmd.env}, start_new_session=True,
            stdin=asyncio.subprocess.DEVNULL, stdout=asyncio.subprocess.PIPE, stderr=asyncio.subprocess.STDOUT,
            limit=1 << 20)
        if self.stopping:  # pressed while it was starting
            self.interrupt()
        async for raw in self.proc.stdout:
            line = raw.decode(errors="replace").rstrip()
            out.write(Text.from_ansi(line))
            on_line(line)
        return await self.proc.wait()

    async def fly_fleet(self, v: dict, planes: list[str]) -> int:
        table = self.query_one(DataTable)

        def show(plane: str, cells: dict) -> None:
            for k, x in cells.items():
                table.update_cell(plane, k, x, update_width=True)

        for p in AIRCRAFT:
            show(p, dict.fromkeys(COLUMNS, "") | {"status": "queued" if p in planes else ""})
        failed = 0
        for p in planes:
            if not self.stopping:
                show(p, {"status": "flying"})
                code = await self.execute(picasim(v, p, f"out/fleet_{p}.csv"), lambda s, p=p: show(p, parse_result(s)))
                failed = failed or code
            show(p, {"status": "stopped" if self.stopping else "failed" if code else "done"})
        return failed

    def hand_over(self, cmd: Command) -> None:
        """MAVProxy has its own prompt: give it the terminal until it exits."""
        with self.suspend():
            # a handler, unlike SIG_IGN, is not inherited: Ctrl-C reaches the script but does not end the TUI
            old = signal.signal(signal.SIGINT, lambda *_: None)
            try:
                code = subprocess.run(cmd.argv, cwd=ROOT, env={**os.environ, **cmd.env}, check=False).returncode
                if code not in (0, 130):
                    input(f"exit code {code}, press Enter to return ")
            finally:
                signal.signal(signal.SIGINT, old)
        self.query_one("#status", Label).update(f"SITL ended (exit code {code})")


def main() -> None:
    Launcher().run()


if __name__ == "__main__":
    main()
