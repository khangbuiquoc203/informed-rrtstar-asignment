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
    "sbp.bench",
    "sbp.analysis",
    "sbp.extensions",
    "sbp.config",
]


@pytest.mark.parametrize("name", SUBPACKAGES)
def test_import(name: str) -> None:
    assert importlib.import_module(name) is not None
