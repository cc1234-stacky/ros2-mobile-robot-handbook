"""Console script entry points bridging `colcon build` installs to `src/*.py` nodes."""

from __future__ import annotations

import importlib.util
import os
import sys
from types import ModuleType


def _load_src_module(module_name: str, filename: str) -> ModuleType:
    candidates = [
        os.path.abspath(os.path.join(os.path.dirname(__file__), "..", "src", filename)),
    ]
    try:
        from ament_index_python.packages import get_package_share_directory
        candidates.append(os.path.join(get_package_share_directory("smartcar_bringup"), "src", filename))
    except Exception:
        pass
    src_path = next((p for p in candidates if os.path.isfile(p)), candidates[0])
    if not os.path.isfile(src_path):
        raise FileNotFoundError(f"Cannot locate node source file in {candidates}")
    # Sibling modules in the same src/ directory (e.g. vision_lane_detector
    # importing vision_cv_pipeline) must be importable by bare name. Under
    # `ros2 run` the console script's sys.path contains the install lib dir,
    # not share/smartcar_bringup/src, so loading by file path alone leaves
    # `from vision_cv_pipeline import ...` raising ModuleNotFoundError at
    # runtime. Running `python3 src/vision_lane_detector.py` masked this
    # because the script's own directory lands on sys.path[0].
    src_dir = os.path.dirname(src_path)
    if src_dir not in sys.path:
        sys.path.insert(0, src_dir)
    spec = importlib.util.spec_from_file_location(module_name, src_path)
    if spec is None or spec.loader is None:
        raise FileNotFoundError(f"Cannot load spec for: {src_path}")
    mod = importlib.util.module_from_spec(spec)
    sys.modules[module_name] = mod
    spec.loader.exec_module(mod)
    return mod


def serial_bridge_main() -> int:
    return int(_load_src_module("serial_bridge_node", "serial_bridge_node.py").main())


def vision_detector_main() -> int:
    return int(_load_src_module("vision_lane_detector", "vision_lane_detector.py").main())


def pid_controller_main() -> int:
    return int(_load_src_module("pid_track_avoid_node", "pid_track_avoid_node.py").main())


def vision_3d_mapper_main() -> int:
    return int(_load_src_module("vision_3d_mapper_node", "vision_3d_mapper_node.py").main())
