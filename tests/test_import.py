"""Smoke test: the package and its subpackages import (keeps CI green before real tests exist)."""

import importlib

import pytest

SUBPACKAGES = [
    "sbp",
    "sbp.core",
    "sbp.env",
    "sbp.ds",
    "sbp.baselines",
    "sbp.planners",
    "sbp.sampling",
    "bench",
    "analysis",
    "extensions",
    "extensions.fcit",
]


@pytest.mark.parametrize("name", SUBPACKAGES)
def test_import(name: str) -> None:
    assert importlib.import_module(name) is not None
