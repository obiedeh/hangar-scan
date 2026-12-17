"""Code-review guard for the no-STL-shortcut rule.

The autonomy package must never import the simulator package and may load
geometry from exactly one file: the hangar STL, through HangarMap. These tests
fail if anyone adds a path from the object STL into the planner, registration
or point cloud code.
"""

import ast
import os

AUTONOMY = os.path.join(os.path.dirname(__file__), "..", "hangarscan", "autonomy")


def _sources():
    for fn in sorted(os.listdir(AUTONOMY)):
        if fn.endswith(".py"):
            path = os.path.join(AUTONOMY, fn)
            with open(path) as f:
                yield fn, f.read()


def test_autonomy_never_imports_the_simulator():
    for fn, src in _sources():
        tree = ast.parse(src)
        for node in ast.walk(tree):
            if isinstance(node, ast.ImportFrom):
                mod = (node.module or "")
                assert not mod.startswith("sim") and ".sim" not in mod and "hangarscan.sim" not in mod, f"{fn} imports {mod}"
            if isinstance(node, ast.Import):
                for a in node.names:
                    assert "hangarscan.sim" not in a.name, f"{fn} imports {a.name}"


def test_only_the_hangar_map_loads_meshes():
    for fn, src in _sources():
        if fn == "hangar_map.py":
            continue
        assert "trimesh.load" not in src and "read_triangle_mesh" not in src and ".stl" not in src.lower(), \
            f"{fn} loads a mesh file"


def test_mission_gets_only_the_hangar_path():
    with open(os.path.join(AUTONOMY, "mission.py")) as f:
        src = f.read()
    assert "hangar_path_for_autonomy" in src
    assert "object_stl" not in src and "object_path" not in src
