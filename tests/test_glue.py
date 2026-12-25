"""The real vehicle script ds_soar.lua on mocked ArduPilot bindings, in closed loop with the glider sim."""

import pytest

from dsoar.sim.closedloop import Scenario
from dsoar.sim.gluesim import run_glue


@pytest.fixture(scope="module", params=[0, 1], ids=["no_station", "station"])
def nominal(request, tmp_path_factory):
    use = request.param
    return use, run_glue(Scenario(W=10, T=26), tmp_path_factory.mktemp("site"), wx_period=0.5 if use else None,
                         events=[(0.0, "param:DS_WX_USE", use), (2.0, "sw", 2), (25.0, "mode", 6)])


def test_engages_loops_and_releases_on_mode_change(nominal):
    _, r = nominal
    assert not r.crashed
    assert "DS: LOOP (captured)" in r.texts
    assert r.enable_calls == [5, 255]  # took control in FBWA, released once
    assert "DS: released (mode)" in r.texts
    assert r.logs.get("DSL", 0) >= 2 and r.logs.get("DSG", 0) > 500


def test_wind_messages_decoded_and_acked(nominal):
    use, r = nominal
    if not use:
        assert "DSWX" not in r.logs and r.acks == []
        return
    assert r.logs["DSWX"] == len(r.acks) >= 50
    assert all(cmd == 31010 and res == 0 for cmd, res, _ in r.acks)
    seqs = [s for *_, s in r.acks]
    assert seqs == sorted(seqs) and seqs[0] == 1


def test_unhealthy_station_rejected_no_engage(tmp_path):
    r = run_glue(Scenario(W=10, T=5), tmp_path, wx_period=0.5, wx_flags=0.0,
                 events=[(0.0, "param:DS_WX_USE", 1), (2.0, "sw", 2)])
    assert all(res == 2 for _, res, _ in r.acks)  # MAV_RESULT_DENIED
    assert r.enable_calls == []
    assert any("not ready: no wind" in t for t in r.texts)


def test_shadow_mode_never_takes_control(tmp_path):
    r = run_glue(Scenario(W=10, T=8), tmp_path, events=[(0.0, "param:DS_MODE", 1), (2.0, "sw", 2)])
    assert "DS: ENTRY (engage)" in r.texts
    assert r.enable_calls == []


def test_default_is_shadow_mode(tmp_path):
    r = run_glue(Scenario(W=10, T=5), tmp_path, events=[(2.0, "sw", 2)], mode=None)
    assert "DS: ENTRY (engage)" in r.texts
    assert r.enable_calls == []


def test_missing_site_blocks_arming(tmp_path):
    r = run_glue(Scenario(W=10, T=3), tmp_path, events=[(1.0, "sw", 2)], with_site=False)
    assert any("no ds_site.lua" in t for t in r.texts)
    assert r.enable_calls == []


def test_mid_switch_slows_down_then_releases(tmp_path):
    r = run_glue(Scenario(W=10, T=28), tmp_path, events=[(2.0, "sw", 2), (12.0, "sw", 1)])
    assert not r.crashed
    assert r.enable_calls == [5, 255]
    assert r.texts.index("DS: EXIT (pilot)") < r.texts.index("DS: released (pilot)")


def test_low_switch_releases_during_exit(tmp_path):
    r = run_glue(Scenario(W=10, T=14), tmp_path, events=[(2.0, "sw", 2), (12.0, "sw", 1), (13.0, "sw", 0)])
    assert "DS: EXIT (pilot)" in r.texts and "DS: released (switch)" in r.texts
    assert r.enable_calls == [5, 255]


@pytest.mark.parametrize("pos, dirn, want", [
    (2, -1, "clockwise"),
    (0, 1, "counter-clockwise"),
    (1, -1, "clockwise"),  # auto: the aircraft arrives turning clockwise
    (None, -1, "counter-clockwise"),  # no reading: DS_DIRN
])
def test_direction_switch(tmp_path, pos, dirn, want):
    r = run_glue(Scenario(W=10, T=5), tmp_path, events=[
        (0.0, "param:DS_DIR_FN", 301), (0.0, "param:DS_DIRN", dirn), (0.0, "aux301", pos), (2.0, "sw", 2)])
    assert [t for t in r.texts if "turning" in t] == ["DS: turning " + want]


def test_direction_switch_off_by_default(tmp_path):
    r = run_glue(Scenario(W=10, T=5), tmp_path, events=[(0.0, "aux301", 0), (0.0, "aux0", 0), (2.0, "sw", 2)])
    assert "DS: turning clockwise" in r.texts
