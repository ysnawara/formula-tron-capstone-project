"""Tests for the FastAPI 24-requirement CI Results REST service and JUnit XML ingestion."""

from __future__ import annotations

from fastapi.testclient import TestClient

from ci_results_api.app import create_app
from ci_results_api.requirements_catalog import REQUIREMENTS_24, TOTAL_SUITE_TESTS
from formula_tron.digital_twin.ci_client import CiResultsClient


def test_requirements_catalog_matches_capstone_spec() -> None:
    assert len(REQUIREMENTS_24) == 24
    assert TOTAL_SUITE_TESTS == 282
    modules = {spec.module for spec in REQUIREMENTS_24}
    assert len(modules) == 10


def test_rest_api_endpoints_and_client() -> None:
    api = create_app()
    client = CiResultsClient(base_url="http://testserver", http_client=TestClient(api))

    assert client.health_check() is True
    runs = client.list_runs()
    assert len(runs) >= 2

    nominal = client.get_run_status("ci-2026-04-02-main-282")
    assert nominal.overall_status == "PASS"
    assert nominal.total_tests == 282
    assert nominal.passed_tests == 282
    assert nominal.passed_requirement_count == 24
    assert nominal.failed_requirement_ids == []

    stress = client.get_run_status("ci-2026-03-28-stress-279")
    assert stress.overall_status == "FAIL"
    assert stress.passed_tests == 279
    assert stress.failed_tests == 3
    assert stress.failed_requirement_ids == ["REQ-07", "REQ-11"]


def test_rest_api_ingest_json_and_junit_xml() -> None:
    api = create_app()
    http = TestClient(api)

    bad_resp = http.post(
        "/api/v1/runs",
        json={
            "ci_run_id": "bad-req",
            "git_sha": "deadbeef",
            "requirement_failures": [{"req_id": "REQ-99", "failed_tests": 1}],
        },
    )
    assert bad_resp.status_code == 422

    junit_xml = """<?xml version="1.0" encoding="utf-8"?>
    <testsuite name="pytest" tests="282" failures="2">
        <testcase classname="test.unit.test_safety" name="test_watchdog_timeout_cutoff">
            <failure message="Watchdog exceeded 2.0s"/>
        </testcase>
        <testcase classname="test.unit.test_mpc_controller" name="test_horizon_tracking">
            <properties>
                <property name="requirement" value="REQ-11"/>
            </properties>
            <failure message="Lateral error 0.15m &gt; 0.12m"/>
        </testcase>
        <testcase classname="test.unit.test_lane_detection" name="test_bev_homography"/>
    </testsuite>
    """
    created = http.post(
        "/api/v1/runs/from-junit",
        json={
            "ci_run_id": "ci-junit-import-01",
            "git_sha": "1234567890abcdef",
            "branch": "pr/42",
            "junit_xml": junit_xml,
        },
    )
    assert created.status_code == 201
    body = created.json()
    assert body["overall_status"] == "FAIL"
    assert body["passed_tests"] == 280
    assert body["failed_tests"] == 2

    ci_client = CiResultsClient(base_url="http://testserver", http_client=http)
    imported = ci_client.get_run_status("ci-junit-import-01")
    assert imported.failed_requirement_ids == ["REQ-11", "REQ-13"]
    assert imported.passed_requirement_count == 22
