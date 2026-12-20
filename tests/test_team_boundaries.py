"""Exercise the independent team entry points and enforce A/B/C/D import boundaries."""
import ast
import json
import os
from pathlib import Path
import subprocess
import sys
import xml.etree.ElementTree as ET

import yaml

from aspire_interfaces.topics import camera_topic
from tools.flight.run import validate_flight_scene
from tools.scenarios.room import DEFAULT_SPEC

ROOT = Path(__file__).resolve().parents[1]


def _imported_modules(path: Path) -> set[str]:
    tree = ast.parse(path.read_text(), filename=str(path))
    modules = set()
    for node in ast.walk(tree):
        if isinstance(node, ast.Import):
            for alias in node.names:
                modules.add(alias.name)
        elif isinstance(node, ast.ImportFrom) and node.level == 0 and node.module:
            modules.add(node.module)
    return modules


def _is_forbidden(module: str, prefixes: tuple[str, ...]) -> bool:
    return any(module == prefix or module.startswith(prefix + ".") for prefix in prefixes)


def _py_files(*paths: str) -> list[Path]:
    result = []
    for item in paths:
        target = ROOT / item
        if target.is_file():
            result.append(target)
        elif target.is_dir():
            result.extend(
                p for p in sorted(target.rglob("*.py")) if "__pycache__" not in p.parts
            )
    return result


def test_scene_author_can_deliver_a_custom_start_and_an_empty_control(tmp_path):
    spec = json.loads(DEFAULT_SPEC.read_text())
    spec["starts"] = {"doorway": [0.3, 1.0, 2.2]}
    spec["person_pose"][:3] = [4.5, 0.5, 0]
    path = tmp_path / "map.json"
    path.write_text(json.dumps(spec))
    runs = []
    for name, options in (("positive", []), ("negative", ["--negative"])):
        out = tmp_path / name
        subprocess.run(
            [
                sys.executable,
                "-m",
                "tools.flight.scene_bundle",
                "--spec",
                str(path),
                "--layout",
                "doorway",
                "--output",
                str(out),
                *options,
            ],
            cwd=ROOT,
            check=True,
        )
        config = json.loads((out / "runtime.json").read_text())
        validate_flight_scene(out, config)
        assert config["fleet_starts"] == [[0.3, 1.0, 2.2]]
        world = ET.parse(out / "scene.sdf")
        pose = world.findtext('./world/include[name="stationary_person"]/pose')
        assert (pose is None) == bool(options)
        truth = json.loads((out / "evaluation-truth.json").read_text())
        assert truth["person"] == (None if options else [4.5, 0.5, 0])
        topics = {
            row["ros_topic_name"] for row in yaml.safe_load((out / "bridge.yaml").read_text())
        }
        for stream in ("depth", "rgb"):
            for channel in ("image", "camera_info"):
                assert camera_topic(0, stream, channel) in topics
        runs.append(config)
    assert runs[0] == runs[1]  # Person presence must not enter the planning configuration.


def test_scene_bundle_adapts_custom_start_height_ceiling_and_multi_person_truth(tmp_path):
    spec = json.loads(DEFAULT_SPEC.read_text())
    spec["bounds"] = [[-4.0, -4.0, 0.0], [4.0, 4.0, 2.5]]
    spec["starts"] = {"low": [0.0, 0.0, 1.3]}
    spec["ground_plane_z"] = -1.0
    spec["people"] = [
        {"model": "person_standing", "pose": [2.0, 1.0, 0.0, 0.0, 0.0, 0.0], "height": 1.75},
        {"model": "person_standing", "pose": [2.0, 1.0, 2.0, 0.0, 0.0, 0.0], "height": 1.75},
    ]
    spec.pop("person_pose", None)
    (tmp_path / "models/person_standing").mkdir(parents=True)
    (tmp_path / "models/person_standing/model.sdf").write_text(
        "<sdf><model name='person_standing'/></sdf>"
    )
    path = tmp_path / "custom.json"
    path.write_text(json.dumps(spec))
    out = tmp_path / "bundle"
    subprocess.run(
        [
            sys.executable,
            "-m",
            "tools.flight.scene_bundle",
            "--spec",
            str(path),
            "--layout",
            "low",
            "--output",
            str(out),
        ],
        cwd=ROOT,
        check=True,
    )
    config = json.loads((out / "runtime.json").read_text())
    validate_flight_scene(out, config)
    assert config["racer_flight_limits"] == [0.7, 2.2]
    assert config["bootstrap_altitudes"] == [0.95, 1.75, 1.3]
    lo, hi = config["racer_flight_limits"]
    assert all(lo + 0.25 <= z <= hi - 0.25 for z in config["bootstrap_altitudes"])
    truth = json.loads((out / "evaluation-truth.json").read_text())
    assert len(truth["people"]) == 2 and truth["people"][1]["position"] == [2.0, 1.0, 2.0]


def test_vision_import_with_only_camera_and_contracts(tmp_path):
    code = """
import sys
class BlockPlanner:
    def find_spec(self, name, path=None, target=None):
        if name.split('.')[0] in {'core', 'annual_runtime', 'tools', 'aspire_planning'}:
            raise AssertionError('visual processing imports ' + name)
sys.meta_path.insert(0, BlockPlanner())
from person_search import node, presence_adapter, registry_evidence
assert node.confirmation_options('registry', False, False)[1] is False
"""
    subprocess.run(
        [sys.executable, "-c", code],
        cwd=tmp_path,
        check=True,
        env={**os.environ, "PYTHONPATH": str(ROOT / "src")},
    )


def test_module_dependency_boundaries_are_decoupled():
    rules = [
        (
            "aspire_interfaces",
            ("src/aspire_interfaces",),
            ("aspire_camera", "person_search", "aspire_planning", "annual_runtime", "core", "tools", "rclpy"),
        ),
        (
            "camera (C)",
            ("src/aspire_camera", "tools/rgbd_scene"),
            ("person_search", "aspire_planning", "annual_runtime", "core", "tools.flight"),
        ),
        (
            "vision (B)",
            ("src/person_search",),
            ("aspire_planning", "annual_runtime", "core", "tools"),
        ),
        (
            "scenarios (D)",
            (
                "tools/scenarios",
                "tools/prepare_sim.py",
                "tools/hm3d/prepare.py",
                "tools/hm3d/person_scene.py",
                "tools/hm3d/archive.py",
                "tools/hm3d/audit.py",
                "tools/hm3d/box_audit.py",
            ),
            ("person_search", "aspire_planning", "annual_runtime", "core", "tools.flight"),
        ),
        (
            "planner src packages (A)",
            ("src/annual_planner", "src/aspire_planning"),
            ("tools", "person_search"),
        ),
        (
            "flight runner (A)",
            ("tools/flight/run.py", "tools/flight/runtime"),
            ("person_search",),
        ),
    ]
    violations = []
    for owner, paths, forbidden in rules:
        for file_path in _py_files(*paths):
            for module in sorted(_imported_modules(file_path)):
                if _is_forbidden(module, forbidden):
                    rel = file_path.relative_to(ROOT)
                    violations.append(f"{owner}: {rel} imports forbidden module {module}")
    assert not violations, "\n".join(violations)
