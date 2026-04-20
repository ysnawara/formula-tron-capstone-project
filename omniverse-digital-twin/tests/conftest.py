"""Pytest configuration and shared fixtures for the Formula-Tron Omniverse Digital Twin."""

from __future__ import annotations

import sys
from pathlib import Path

import pytest
from fastapi.testclient import TestClient

TWIN_ROOT = Path(__file__).resolve().parents[1]
EXT_PY_ROOT = TWIN_ROOT / "exts" / "formula_tron.digital_twin"

for p in (TWIN_ROOT, EXT_PY_ROOT):
    if str(p) not in sys.path:
        sys.path.insert(0, str(p))

from ci_results_api.app import create_app  # noqa: E402
from formula_tron.digital_twin.ci_client import CiResultsClient  # noqa: E402


@pytest.fixture(scope="session")
def repo_root() -> Path:
    return TWIN_ROOT.parent


@pytest.fixture(scope="session")
def urdf_xacro_path(repo_root: Path) -> Path:
    return (
        repo_root
        / "gazebo-sim"
        / "f1tenth_ws"
        / "src"
        / "f1tenth_gazebo_sim"
        / "urdf"
        / "f1tenth_camera.urdf.xacro"
    )


@pytest.fixture(scope="session")
def sample_runs_dir() -> Path:
    return TWIN_ROOT / "sample_runs"


@pytest.fixture()
def ci_client() -> CiResultsClient:
    api = create_app()
    return CiResultsClient(base_url="http://testserver", http_client=TestClient(api))
