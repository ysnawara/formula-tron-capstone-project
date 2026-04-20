"""FastAPI REST service exposing Formula-Tron's 282-test / 24-requirement pytest CI results."""

from __future__ import annotations

import json
import xml.etree.ElementTree as ET
from pathlib import Path
from typing import Any, Optional

from fastapi import FastAPI, HTTPException
from pydantic import BaseModel, Field

from .requirements_catalog import REQUIREMENTS_24, TOTAL_SUITE_TESTS


class RequirementStatusPayload(BaseModel):
    req_id: str
    failed_tests: int = Field(default=0, ge=0)


class IngestCiRunRequest(BaseModel):
    ci_run_id: str
    git_sha: str
    branch: str = "main"
    requirement_failures: list[RequirementStatusPayload] = Field(default_factory=list)


class IngestJunitXmlRequest(BaseModel):
    ci_run_id: str
    git_sha: str
    branch: str = "main"
    junit_xml: str


def _build_run_record(
    ci_run_id: str,
    git_sha: str,
    branch: str,
    failures_by_req: dict[str, int],
) -> dict[str, Any]:
    req_entries: list[dict[str, Any]] = []
    total_passed = 0
    total_failed = 0

    for spec in REQUIREMENTS_24:
        failed = min(spec.tests_total, max(0, int(failures_by_req.get(spec.req_id, 0))))
        passed = spec.tests_total - failed
        total_passed += passed
        total_failed += failed
        req_entries.append(
            {
                "req_id": spec.req_id,
                "module": spec.module,
                "title": spec.title,
                "threshold": spec.threshold,
                "status": "PASS" if failed == 0 else "FAIL",
                "tests_passed": passed,
                "tests_total": spec.tests_total,
            }
        )

    return {
        "ci_run_id": ci_run_id,
        "git_sha": git_sha,
        "branch": branch,
        "overall_status": "PASS" if total_failed == 0 else "FAIL",
        "total_tests": TOTAL_SUITE_TESTS,
        "passed_tests": total_passed,
        "failed_tests": total_failed,
        "requirements": req_entries,
    }


def _default_seed_runs() -> dict[str, dict[str, Any]]:
    return {
        "ci-2026-04-02-main-282": _build_run_record(
            ci_run_id="ci-2026-04-02-main-282",
            git_sha="7f3a434dfb7b3744b3cb37dac324e7312d0a3925",
            branch="main",
            failures_by_req={},
        ),
        "ci-2026-03-28-stress-279": _build_run_record(
            ci_run_id="ci-2026-03-28-stress-279",
            git_sha="6f210b4c8d12a7e9045cc31b8902a1d4f1187e03",
            branch="feat/high-speed-mpc-tuning",
            failures_by_req={"REQ-07": 1, "REQ-11": 2},
        ),
    }


_KEYWORD_TO_REQ: tuple[tuple[str, str], ...] = (
    ("latency", "REQ-07"),
    ("tracking", "REQ-11"),
    ("mpc", "REQ-11"),
    ("bicycle", "REQ-10"),
    ("vehicle_model", "REQ-10"),
    ("watchdog", "REQ-13"),
    ("obstacle", "REQ-15"),
    ("depth", "REQ-15"),
    ("safety", "REQ-14"),
    ("lane_detection", "REQ-05"),
    ("bev", "REQ-04"),
    ("track_detection", "REQ-02"),
    ("lap_timer", "REQ-19"),
    ("vesc", "REQ-18"),
    ("config", "REQ-17"),
    ("launch", "REQ-23"),
)


def create_app(seed_json_path: Optional[str | Path] = None) -> FastAPI:
    api = FastAPI(
        title="Formula-Tron CI Traceability API",
        version="0.1.0",
        description="Maps GitHub Actions pytest runs to Formula-Tron's 24 system requirements for the Omniverse Digital Twin.",
    )

    store: dict[str, dict[str, Any]] = _default_seed_runs()
    if seed_json_path is not None and Path(seed_json_path).exists():
        loaded = json.loads(Path(seed_json_path).read_text(encoding="utf-8"))
        for item in loaded.get("runs", []):
            store[str(item["ci_run_id"])] = item

    @api.get("/api/v1/health")
    def health() -> dict[str, object]:
        return {
            "status": "ok",
            "requirements_count": len(REQUIREMENTS_24),
            "suite_tests": TOTAL_SUITE_TESTS,
        }

    @api.get("/api/v1/requirements")
    def list_requirements() -> dict[str, object]:
        return {
            "total_requirements": len(REQUIREMENTS_24),
            "total_tests": TOTAL_SUITE_TESTS,
            "requirements": [
                {
                    "req_id": r.req_id,
                    "module": r.module,
                    "title": r.title,
                    "tests_total": r.tests_total,
                    "threshold": r.threshold,
                }
                for r in REQUIREMENTS_24
            ],
        }

    @api.get("/api/v1/runs")
    def list_runs() -> dict[str, object]:
        summaries = [
            {
                "ci_run_id": r["ci_run_id"],
                "git_sha": r["git_sha"],
                "branch": r["branch"],
                "overall_status": r["overall_status"],
                "passed_tests": r["passed_tests"],
                "total_tests": r["total_tests"],
            }
            for r in store.values()
        ]
        return {"runs": summaries}

    @api.get("/api/v1/runs/{ci_run_id}")
    def get_run(ci_run_id: str) -> dict[str, Any]:
        if ci_run_id not in store:
            raise HTTPException(status_code=404, detail=f"CI run '{ci_run_id}' not found")
        return store[ci_run_id]

    @api.post("/api/v1/runs", status_code=201)
    def ingest_run(req: IngestCiRunRequest) -> dict[str, Any]:
        valid_ids = {r.req_id for r in REQUIREMENTS_24}
        failures: dict[str, int] = {}
        for item in req.requirement_failures:
            if item.req_id not in valid_ids:
                raise HTTPException(
                    status_code=422, detail=f"Unknown requirement ID '{item.req_id}'"
                )
            failures[item.req_id] = item.failed_tests

        record = _build_run_record(
            ci_run_id=req.ci_run_id,
            git_sha=req.git_sha,
            branch=req.branch,
            failures_by_req=failures,
        )
        store[req.ci_run_id] = record
        return record

    @api.post("/api/v1/runs/from-junit", status_code=201)
    def ingest_junit_xml(req: IngestJunitXmlRequest) -> dict[str, Any]:
        try:
            root = ET.fromstring(req.junit_xml)
        except ET.ParseError as exc:
            raise HTTPException(status_code=400, detail=f"Invalid JUnit XML: {exc}") from exc

        failures: dict[str, int] = {}
        valid_ids = {r.req_id for r in REQUIREMENTS_24}
        for testcase in root.iter("testcase"):
            has_failure = (
                testcase.find("failure") is not None or testcase.find("error") is not None
            )
            if not has_failure:
                continue

            classname = testcase.attrib.get("classname", "")
            name = testcase.attrib.get("name", "")
            combined = f"{classname}.{name}".lower()

            mapped_req: Optional[str] = None
            for prop in testcase.findall("./properties/property"):
                if prop.attrib.get("name") == "requirement" and prop.attrib.get("value") in valid_ids:
                    mapped_req = prop.attrib["value"]
                    break

            if mapped_req is None:
                for kw, req_id in _KEYWORD_TO_REQ:
                    if kw in combined:
                        mapped_req = req_id
                        break

            target_req = mapped_req or "REQ-24"
            failures[target_req] = failures.get(target_req, 0) + 1

        record = _build_run_record(
            ci_run_id=req.ci_run_id,
            git_sha=req.git_sha,
            branch=req.branch,
            failures_by_req=failures,
        )
        store[req.ci_run_id] = record
        return record

    return api


app = create_app()
