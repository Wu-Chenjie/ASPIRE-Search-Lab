import os
from pathlib import Path
import subprocess
import sys

import pytest

ROOT = Path(__file__).resolve().parents[1]
# The ROS installation provides core and annual_runtime in installed mode.
sys.path[:0] = [str(ROOT), str(ROOT / "src")]
if os.environ.get("ANNUAL_TEST_INSTALLED") != "1":
    sys.path.insert(0, str(ROOT / "src/annual_planner/src"))


@pytest.fixture(scope="session")
def boost_headers():
    from native_probe import compiler

    probe = subprocess.run(
        [compiler(), "-std=c++17", "-x", "c++", "-fsyntax-only", "-"],
        input="#include <boost/property_tree/json_parser.hpp>\n",
        capture_output=True,
        text=True,
    )
    if probe.returncode:
        pytest.skip("Boost property_tree headers unavailable")
