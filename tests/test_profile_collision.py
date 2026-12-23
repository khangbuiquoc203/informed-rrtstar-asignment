"""The attribution of profile time to modules: disjoint shares that add up, collision counted."""

import importlib.util
import sys
from pathlib import Path

SCRIPTS = Path(__file__).resolve().parents[1] / "scripts"
spec = importlib.util.spec_from_file_location("profile_collision", SCRIPTS / "profile_collision.py")
PC = importlib.util.module_from_spec(spec)
sys.modules["profile_collision"] = PC
spec.loader.exec_module(PC)


def test_shares_of_fcit_lite(monkeypatch):
    module, cls, params, _ = PC.PLANNERS["FCITLite"]
    monkeypatch.setitem(PC.PLANNERS, "FCITLite", (module, cls, params, 200))
    row = PC.profile("FCITLite", "C2_w2_s100")
    share = {k: float(v) for k, v in row.items() if k.startswith("share_")}
    assert abs(sum(share.values()) - 1.0) < 1e-3
    assert all(0.0 <= v <= 1.0 for v in share.values())
    assert share["share_neighbours"] == share["share_tree"] == 0.0     # it uses neither module
    assert share["share_collision"] > 0.4 and share["share_sampling"] > 0.0


def test_nested_calls_are_counted_once():
    class Stats:
        checker, planner = ("/x/sbp/env/collision.py", 1, "f"), ("/x/sbp/planners/p.py", 1, "solve")
        inner, numpy = ("/x/sbp/env/collision.py", 9, "g"), ("/np.py", 1, "any")
        stats = {checker: (1, 1, 1.0, 5.0, {planner: (1, 1, 1.0, 5.0)}),
                 inner: (1, 1, 2.0, 4.0, {checker: (1, 1, 2.0, 4.0)}),
                 numpy: (1, 1, 2.0, 2.0, {inner: (1, 1, 2.0, 2.0)})}
    assert PC.entered(Stats, "env/collision.py") == 5.0
