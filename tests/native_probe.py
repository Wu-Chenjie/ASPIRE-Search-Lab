"""Compile and run host checks against the same C++ headers as RACER."""

from pathlib import Path
import shutil
import subprocess

import pytest

TESTS = Path(__file__).resolve().parent
ROOT = TESTS.parent
HEADERS = ROOT / "tools/flight/overlays"
STRICT = ("-Wall", "-Wextra", "-Werror")


def compiler():
    cxx = shutil.which("c++")
    if not cxx:
        pytest.skip("C++17 compiler unavailable")
    return cxx


def compile_run(tmp_path, source, stdin="", *, headers=HEADERS, flags=("-O2",)):
    if isinstance(source, str):
        cpp = tmp_path / "probe.cpp"
        cpp.write_text(source)
    else:
        cpp = source
    binary = tmp_path / "probe"
    build = subprocess.run(
        [compiler(), "-std=c++17", "-pthread", *flags, "-I", headers, cpp, "-o", binary],
        capture_output=True,
        text=True,
    )
    assert build.returncode == 0, build.stderr
    return subprocess.run([binary], input=stdin, check=True, capture_output=True, text=True)
