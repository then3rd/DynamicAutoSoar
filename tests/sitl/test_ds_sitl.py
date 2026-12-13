"""SITL end-to-end (P3). Opt-in: `uv run pytest -m sitl` with a built ArduPilot at $AP or external/ardupilot.

Scenario: launch tools/run_sitl.sh components headless, climb above the crest, engage, expect LOOP and >= 5
DSL loop records, then a mode change releases. Not yet run: the ArduPilot build is a pending step."""

import os
from pathlib import Path

import pytest

ROOT = Path(__file__).resolve().parents[2]
AP = Path(os.environ.get("AP", ROOT / "external" / "ardupilot"))

pytestmark = pytest.mark.sitl


@pytest.mark.skipif(not (AP / "build" / "sitl" / "bin" / "arduplane").exists(), reason="ArduPlane SITL not built")
def test_sitl_loops():
    pytest.skip("SITL scenario driver not implemented until the SITL build is available (P3)")
