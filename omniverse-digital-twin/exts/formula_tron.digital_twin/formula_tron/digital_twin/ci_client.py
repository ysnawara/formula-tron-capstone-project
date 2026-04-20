"""REST client linking Omniverse replay sessions to Formula-Tron's 24-requirement pytest CI API."""

from __future__ import annotations

import json
import urllib.error
import urllib.request
from dataclasses import dataclass
from typing import Any, Optional


@dataclass(frozen=True)
class RequirementResult:
    req_id: str
    title: str
    module: str
    status: str  # "PASS" | "FAIL"
    tests_passed: int
    tests_total: int

    @property
    def passed(self) -> bool:
        return self.status.upper() == "PASS" and self.tests_passed == self.tests_total


@dataclass(frozen=True)
class CiRunStatus:
    ci_run_id: str
    git_sha: str
    branch: str
    overall_status: str
    total_tests: int
    passed_tests: int
    failed_tests: int
    requirements: list[RequirementResult]

    @property
    def passed_requirement_count(self) -> int:
        return sum(1 for req in self.requirements if req.passed)

    @property
    def failed_requirement_ids(self) -> list[str]:
        return [req.req_id for req in self.requirements if not req.passed]


class CiResultsClient:
    """
    Queries the Formula-Tron CI Results REST API for 24-requirement pytest pass/fail status.

    Uses Python's standard-library urllib by default so the extension runs inside
    NVIDIA Omniverse Kit's embedded Python with zero extra pip dependencies, while
    accepting an optional in-process test client for FastAPI pytest suites.
    """

    def __init__(
        self,
        base_url: str = "http://127.0.0.1:8088",
        timeout_s: float = 5.0,
        http_client: Optional[Any] = None,
    ) -> None:
        self.base_url = base_url.rstrip("/")
        self.timeout_s = timeout_s
        self._http_client = http_client

    def _get_json(self, path: str) -> tuple[int, dict[str, Any]]:
        if self._http_client is not None:
            resp = self._http_client.get(path)
            resp.raise_for_status()
            return int(resp.status_code), dict(resp.json())

        url = f"{self.base_url}{path}"
        req = urllib.request.Request(url, headers={"Accept": "application/json"}, method="GET")
        with urllib.request.urlopen(req, timeout=self.timeout_s) as resp:
            status = int(resp.status)
            data = json.loads(resp.read().decode("utf-8"))
            return status, dict(data)

    def health_check(self) -> bool:
        try:
            status, _body = self._get_json("/api/v1/health")
            return status == 200
        except Exception:
            return False

    def list_runs(self) -> list[dict[str, object]]:
        _status, body = self._get_json("/api/v1/runs")
        return list(body["runs"])

    def get_run_status(self, ci_run_id: str) -> CiRunStatus:
        _status, body = self._get_json(f"/api/v1/runs/{ci_run_id}")

        reqs = [
            RequirementResult(
                req_id=str(item["req_id"]),
                title=str(item["title"]),
                module=str(item["module"]),
                status=str(item["status"]),
                tests_passed=int(item["tests_passed"]),
                tests_total=int(item["tests_total"]),
            )
            for item in body["requirements"]
        ]
        return CiRunStatus(
            ci_run_id=str(body["ci_run_id"]),
            git_sha=str(body["git_sha"]),
            branch=str(body["branch"]),
            overall_status=str(body["overall_status"]),
            total_tests=int(body["total_tests"]),
            passed_tests=int(body["passed_tests"]),
            failed_tests=int(body["failed_tests"]),
            requirements=reqs,
        )
