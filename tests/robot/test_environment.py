"""Environment loaders: the plug shape, machine-enforced.

Every bundled benchmark's entry_point (and the simulator's native one)
resolves to a module exposing LOADER with every name in
LOADER_INTERFACE; a module without LOADER or with a hole in it fails
loud. No simulator boots here; simulator imports live inside create().
"""

from __future__ import annotations

import pytest
import yaml

from openrua.config import paths
from openrua.robot.sim.bridge import environments as environment


def _bundled_entry_points():
    for e in paths.available("benchmarks"):
        yield paths.entry_point("benchmarks", yaml.safe_load(e.path.read_text())["entry_point"], e.path)
    for e in paths.available("simulators"):
        native = yaml.safe_load(e.path.read_text()).get("native")
        if native:
            yield paths.entry_point("benchmarks", native["entry_point"], e.path)


def test_every_bundled_entry_point_loads_a_full_loader():
    specs = list(_bundled_entry_points())
    assert len(specs) >= 4
    for spec in specs:
        loader = environment.load(spec)
        for name in environment.LOADER_INTERFACE:
            assert hasattr(loader, name), f"{spec} missing {name}"


def test_a_loader_file_of_your_own_and_the_holes_it_can_have(tmp_path):
    good = tmp_path / "good.py"
    good.write_text("class L:\n" + "".join(
        f"    def {n}(self, *a, **k): pass\n" for n in environment.LOADER_INTERFACE) + "LOADER = L()\n")
    assert hasattr(environment.load(str(good)), "success")
    (tmp_path / "none.py").write_text("x = 1\n")
    with pytest.raises(ValueError, match="no LOADER"):
        environment.load(str(tmp_path / "none.py"))
    (tmp_path / "hole.py").write_text("class L:\n    def create(self): pass\nLOADER = L()\n")
    with pytest.raises(ValueError, match="lacks"):
        environment.load(str(tmp_path / "hole.py"))
    with pytest.raises(ModuleNotFoundError):
        environment.load("openrua.robot.sim.bridge.environments.no_such")


def test_robocerebra_cases_are_numbered_and_goals_parsed(tmp_path):
    from openrua.robot.sim.bridge.environments import robocerebra
    root = tmp_path / "RoboCerebra_Bench"
    for n in (1, 10, 2):
        d = root / "Ideal" / f"case{n}"
        d.mkdir(parents=True)
        (d / "scene.bddl").write_text("")
    (root / "Ideal" / "notes").mkdir()                       # no bddl: not a case
    cases = robocerebra._cases(root, "Ideal")
    assert [c.name for c in cases] == ["case1", "case2", "case10"]   # numeric, not lexical
    with pytest.raises(FileNotFoundError, match="have: Ideal"):
        robocerebra._cases(root, "Mix")
    assert robocerebra._bench_root({"task": {"dataset_root": str(root)}}) == root


def test_libero_settings_are_written_without_importing_libero(tmp_path, monkeypatch):
    """The settings file pre-empts LIBERO's import-time stdin prompt, so
    writing it must not itself import libero (a dotted find_spec would)."""
    import sys
    pkg = tmp_path / "site" / "libero"
    (pkg / "libero").mkdir(parents=True)
    (pkg / "__init__.py").write_text("raise RuntimeError('libero imported')\n")
    (pkg / "libero" / "__init__.py").write_text("")
    monkeypatch.syspath_prepend(str(tmp_path / "site"))
    monkeypatch.delitem(sys.modules, "libero", raising=False)
    monkeypatch.setenv("LIBERO_CONFIG_PATH", str(tmp_path / "cfg"))
    from openrua.robot.sim.bridge.environments.libero import write_libero_settings
    import yaml
    path = write_libero_settings()
    assert "libero" not in sys.modules
    got = yaml.safe_load(path.read_text())
    assert got["bddl_files"] == str(pkg / "libero" / "bddl_files")


def test_libero_settings_find_a_fork_whose_top_level_is_a_namespace_package(tmp_path, monkeypatch):
    """LIBERO-Plus and LIBERO-Mem ship libero/ without an __init__.py."""
    import sys
    pkg = tmp_path / "site" / "libero"
    (pkg / "libero").mkdir(parents=True)                # no top-level __init__.py
    (pkg / "libero" / "__init__.py").write_text("")
    monkeypatch.syspath_prepend(str(tmp_path / "site"))
    monkeypatch.delitem(sys.modules, "libero", raising=False)
    monkeypatch.setenv("LIBERO_CONFIG_PATH", str(tmp_path / "cfg"))
    from openrua.robot.sim.bridge.environments.libero import write_libero_settings
    import yaml
    got = yaml.safe_load(write_libero_settings().read_text())
    assert got["bddl_files"] == str(pkg / "libero" / "bddl_files")


def test_libero_family_loaders_write_the_settings_before_importing_the_fork():
    """Every loader over a LIBERO fork pre-empts the fork's import-time
    stdin prompt (the bridge's stdin is the control line: the prompt
    would eat the first request and the runner would wait forever)."""
    import ast, inspect, textwrap
    from openrua.robot.sim.bridge.environments import libero, robocerebra
    for mod in (libero, robocerebra):
        fn = ast.parse(textwrap.dedent(inspect.getsource(mod.LOADER.create))).body[0]

        def harmless(s):          # a docstring, or an import that is not the fork
            if isinstance(s, ast.Expr) and isinstance(s.value, ast.Constant):
                return True
            if isinstance(s, (ast.Import, ast.ImportFrom)):
                names = [a.name for a in s.names] + [getattr(s, "module", None) or ""]
                return not any("libero" in n for n in names)
            return False

        first = next(s for s in fn.body if not harmless(s))
        assert (isinstance(first, ast.Expr) and isinstance(first.value, ast.Call)
                and getattr(first.value.func, "id", None) == "write_libero_settings"), mod.__name__


def test_libero_mem_reset_clears_a_previous_overshoot():
    from types import SimpleNamespace
    from openrua.robot.sim.bridge.environments.libero import LiberoLoader

    # The pinned fork's reset_subgoal_progress clears the counters but not this flag.
    task = SimpleNamespace(_overshot=True, reset_subgoal_progress=lambda: None)
    env = SimpleNamespace(env=task, reset=lambda: None, set_init_state=lambda state: None)
    LiberoLoader().reset(env, {}, [1])
    assert task._overshot is False
