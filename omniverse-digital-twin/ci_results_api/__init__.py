"""CI Results REST API package for Formula-Tron's 24 system requirements."""

from .requirements_catalog import REQUIREMENTS_24, TOTAL_SUITE_TESTS, RequirementSpec
from .app import app, create_app

__all__ = ["REQUIREMENTS_24", "TOTAL_SUITE_TESTS", "RequirementSpec", "app", "create_app"]
