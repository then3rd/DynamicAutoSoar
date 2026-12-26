"""Launcher TUI: commands per target, and runs with stub commands (needs the tui extra)."""

import asyncio

import pytest

pytest.importorskip("textual")

from textual.widgets import DataTable, Input, RichLog, SelectionList, TabbedContent

from dsoar.tools import tui
from dsoar.tools.tui import Command, Launcher

PICA = {"W": "14", "TURB": "0", "GUST": "0.2", "T": "", "HEADLESS": False}


def test_commands():
    c = tui.picasim(PICA | {"rc": True}, "Ahi")
    assert c.argv == ["tools/run_picasim.sh", "--rc"]
    assert c.env == {"PLANE": "Ahi", "HEADLESS": "", "W": "14", "TURB": "0", "GUST": "0.2"}
    assert tui.picasim(PICA | {"site": "UtahRidge"}, "Ahi").env["SCENERY"] == "UtahRidge"
    c = tui.picasim(PICA | {"T": "60", "HEADLESS": True}, "Ahi", "out/fleet_Ahi.csv")
    assert c.argv == ["tools/run_picasim.sh", "--csv", "out/fleet_Ahi.csv", "--T", "60"]
    assert c.env["HEADLESS"] == "1"
    v = {"W": "10", "gust": "0", "noise": "1", "T": "5", "plot": False}
    assert tui.closed_loop(v).argv == ["uv", "run", "dsoar-sim", "--W", "10", "--gust", "0", "--noise", "1", "--T", "5"]
    assert tui.closed_loop(v | {"plot": True}).argv[2:5] == ["--extra", "viz", "dsoar-sim"]
    assert tui.sitl({"W": "10", "HEADLESS": True}) == (["tools/run_sitl.sh"], {"W": "10", "HEADLESS": "1"})


def test_parse_result():
    from dsoar.sim.closedloop import Result

    r = Result([], [], [], True, 3.0, 5.25, 0.01)
    assert tui.parse_result(r.summary().splitlines()[0]) == {"loops": "0", "crashed": "yes", "peak g": "5.2"}
    assert tui.parse_result("wobble (RMS above ~1 Hz, deg/s): p=1.0 q=2.5 r=3.0") == {"wobble p/q/r": "1.0/2.5/3.0"}
    assert tui.parse_result("t=  3.0 ACTIVE") == {}


def drive(scenario, target):
    async def go():
        app = Launcher()
        async with app.run_test(size=(110, 40)) as pilot:
            app.query_one(TabbedContent).active = target
            await pilot.pause()
            await asyncio.wait_for(scenario(app, pilot), 20)

    asyncio.run(go())


async def until(pilot, cond):
    while not cond():
        await pilot.pause(0.02)


def text(app):
    return "\n".join(s.text for s in app.query_one(RichLog).lines)


def test_launch_and_bad_number(monkeypatch):
    monkeypatch.setattr(tui, "closed_loop", lambda v: Command(["sh", "-c", "echo wind=$X"], {"X": v["W"]}))

    async def scenario(app, pilot):
        app.query_one("#sim-W", Input).value = ""
        await pilot.press("ctrl+r")
        assert not app.busy
        app.query_one("#sim-W", Input).value = "12"
        await pilot.press("ctrl+r")
        await until(pilot, lambda: not app.busy and "wind=12" in text(app))

    drive(scenario, "sim")


def test_fleet_continues_after_failure(monkeypatch):
    sh = "echo 'loops=4 crashed=False min_clear=9.0 m peak_n=5.0 g rms_path/R=0.01'; [ $P != Jart ]"
    monkeypatch.setattr(tui, "picasim", lambda v, p, csv: Command(["sh", "-c", sh], {"P": p}))

    async def scenario(app, pilot):
        app.query_one(SelectionList).deselect("Ahi")
        await pilot.press("ctrl+r")
        table = app.query_one(DataTable)
        await until(pilot, lambda: not app.busy and table.get_cell("ASW15", "status") == "done")
        assert table.get_cell("Jart", "status") == "failed"
        assert table.get_cell("Tigger", "loops") == "4"
        assert table.get_cell("Ahi", "status") == ""

    drive(scenario, "fleet")


@pytest.mark.parametrize("key", ["ctrl+s", "ctrl+q"])
def test_stop_lets_the_script_clean_up(monkeypatch, tmp_path, key):
    sh = f"trap 'sleep 0.3; touch {tmp_path}/clean' EXIT; trap 'exit 130' INT; echo up; sleep 30"
    monkeypatch.setattr(tui, "picasim", lambda v, p, csv: Command(["bash", "-c", sh], {}))

    async def scenario(app, pilot):
        await pilot.press("ctrl+r")
        await until(pilot, lambda: "\nup" in text(app))
        await pilot.press(key)
        await until(pilot, lambda: not app.busy)
        assert (tmp_path / "clean").exists()
        assert app.query_one(DataTable).get_cell("Ahi", "status") == "stopped"

    drive(scenario, "fleet")
