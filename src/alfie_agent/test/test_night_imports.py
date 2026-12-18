"""The night code reaches the robot through nothing but its Ctx.

A night job must not speak, move the robot or call a tool: it gets a
``night.Ctx`` (the vault, its state, a model request). That held by
convention, in a process where ``tools.robot`` holds the body. This makes it
a check: the runner and the jobs may import from alfie_agent only the modules
that read and write memory files.
"""
import ast
from pathlib import Path

import alfie_agent

PKG = Path(alfie_agent.__file__).resolve().parent

# What night.py and night_jobs/*.py may import from alfie_agent. Adding a
# module here is a decision: it must not reach ROS, the body, speech or tools
# the model can call.
ALLOWED = {
    "alfie_agent",                  # "from alfie_agent import night, entities, ..."
    "alfie_agent.night",
    "alfie_agent.night_store",      # pure: the state dir's names and file rules
    "alfie_agent.claims",           # pure: the rules about a pair of facts
    "alfie_agent.entities",
    "alfie_agent.memory",
    "alfie_agent.night_jobs",
    "alfie_agent.tools.facts",
    "alfie_agent.tools.vault",
    "alfie_agent.tools.memory_tools",
}
# from alfie_agent import X / from alfie_agent.tools import X
ALLOWED_NAMES = {"night", "night_store", "claims", "entities", "memory", "night_jobs"}
ALLOWED_TOOLS = {"facts", "vault", "memory_tools"}
FORBIDDEN_ROOTS = {"rclpy", "alfie_msgs", "std_msgs", "std_srvs", "geometry_msgs",
                   "sensor_msgs"}


def _imports(path):
    tree = ast.parse(path.read_text(), str(path))
    for node in ast.walk(tree):
        if isinstance(node, ast.Import):
            for a in node.names:
                yield node.lineno, a.name, None
        elif isinstance(node, ast.ImportFrom) and node.level == 0:
            for a in node.names:
                yield node.lineno, node.module or "", a.name


def _night_modules():
    return ([PKG / "night.py", PKG / "night_store.py"]
            + sorted((PKG / "night_jobs").glob("*.py")))


def _problem(module, name):
    root = module.split(".")[0]
    if root in FORBIDDEN_ROOTS:
        return "a ROS import"
    if root != "alfie_agent":
        return None
    if module == "alfie_agent":
        return None if name in ALLOWED_NAMES else f"alfie_agent.{name}"
    if module == "alfie_agent.tools":
        return None if name in ALLOWED_TOOLS else f"alfie_agent.tools.{name}"
    if module.startswith("alfie_agent.night_jobs"):
        return None
    return None if module in ALLOWED else module


def test_the_night_modules_exist():
    names = {p.name for p in _night_modules()}
    assert {"night.py", "night_store.py", "apply.py", "consolidate.py", "digest.py",
            "housekeeping.py", "measure.py", "jobs.py", "proposals.py",
            "verify.py"} <= names


def test_night_code_imports_only_the_memory_modules():
    bad = []
    for path in _night_modules():
        for line, module, name in _imports(path):
            why = _problem(module, name)
            if why:
                bad.append(f"{path.relative_to(PKG)}:{line}: {why}")
    assert not bad, "night code may not import: " + "; ".join(bad)


def test_the_check_catches_a_tool_and_a_ros_import():
    assert _problem("alfie_agent.tools", "robot") == "alfie_agent.tools.robot"
    assert _problem("alfie_agent", "body") == "alfie_agent.body"
    assert _problem("alfie_agent.agent_node", "AgentNode") == "alfie_agent.agent_node"
    assert _problem("rclpy.node", "Node") == "a ROS import"
    assert _problem("alfie_agent.tools.facts", "rows") is None
    assert _problem("json", None) is None


def test_claims_imports_nothing_from_the_package():
    """claims.py is pure (text in, booleans and words out): the write gate, the
    night jobs and the eval share it, so it may not pull in the vault."""
    path = PKG / "claims.py"
    got = [(line, module, name) for line, module, name in _imports(path)
           if module.split(".")[0] == "alfie_agent"]
    tree = ast.parse(path.read_text(), str(path))
    relative = [n.lineno for n in ast.walk(tree)
                if isinstance(n, ast.ImportFrom) and n.level > 0]
    assert not got and not relative
    assert {m for _, m, _ in _imports(path)} <= {"re", "collections"}


def test_night_store_imports_nothing_from_the_package():
    """night_store.py is the state dir's names and file rules: night.py uses
    it and must stay ignorant of its jobs, so it may import only the
    standard library."""
    path = PKG / "night_store.py"
    got = [(line, module, name) for line, module, name in _imports(path)
           if module.split(".")[0] == "alfie_agent"]
    tree = ast.parse(path.read_text(), str(path))
    relative = [n.lineno for n in ast.walk(tree)
                if isinstance(n, ast.ImportFrom) and n.level > 0]
    assert not got and not relative
    assert {m for _, m, _ in _imports(path)} <= {"json", "os", "re", "stat", "tempfile",
                                                 "pathlib"}
