"""Validate the published Orin entry points against the actual sync selection."""
import ast
from pathlib import Path
import sys
import unittest


ROOT = Path(__file__).resolve().parents[2]
PROJECT_TOOLS = ROOT / "tools/project"
sys.path.insert(0, str(PROJECT_TOOLS))
from sync_orin import local_files


class OrinRuntimeTests(unittest.TestCase):
    def test_documented_validation_entries_and_local_dependencies_are_selected(self):
        expected = {
            "tools/project/" + name for name in (
                "ao_software_validation.py",
                "benchmark_mujoco_orin.py",
                "check_imu_device.py",  # Invoked by start_imu.sh.
                "impedance_ros.py",  # Spawned by test_impedance_ros.py.
                "mit_latency.py",
                "ref01_stale_validation.py",
                "ros_workspace.sh",
                "start_imu.sh",
                "test_impedance_ros.py",
                "test_mit_feedback_pty.py",
                "test_mit_pair_pty.py",
                "test_ph_exo_cycle_ros.py",
                "test_ph_exo_default_launch.py",
                "test_ref01_dynamic.py",
                "test_ref01_dynamic_mit.py",
                "test_ref01_manager.py",
                "test_ref01_mit_ros.py",
                "test_ref01_native_ros.py",
                "verify_imu_stream.py",
            )
        }
        selected = local_files(ROOT)
        self.assertFalse(expected - selected.keys(), sorted(expected - selected.keys()))

        # Check sibling imports for every deployed Python tool, including imports
        # inside optional branches. ROS and PyPI modules come from the environment.
        siblings = {p.stem: p.relative_to(ROOT).as_posix() for p in PROJECT_TOOLS.glob("*.py")}
        for source in sorted(set(siblings.values()) & selected.keys()):
            with self.subTest(source=source):
                tree = ast.parse((ROOT / source).read_text(encoding="utf-8"), filename=source)
                imports = {
                    alias.name.split(".")[0]
                    for node in ast.walk(tree) if isinstance(node, ast.Import)
                    for alias in node.names
                }
                imports.update(
                    node.module.split(".")[0]
                    for node in ast.walk(tree)
                    if isinstance(node, ast.ImportFrom) and node.level == 0 and node.module
                )
                absent = {siblings[module] for module in imports & siblings.keys()} - selected.keys()
                self.assertFalse(absent, sorted(absent))


if __name__ == "__main__":
    unittest.main()
