#!/usr/bin/env python3
"""
Pytest configuration and shared fixtures.

This file is automatically loaded by pytest and provides common fixtures
for all tests.
"""

import pytest
import sys
import os

# Add workspace src to path for imports
workspace_root = os.path.abspath(os.path.join(os.path.dirname(__file__), '../..'))
sys.path.insert(0, workspace_root)


@pytest.fixture(scope="session", autouse=True)
def setup_test_environment():
    """Setup test environment before running tests."""
    # This runs once before all tests
    yield
    # Cleanup after all tests (if needed)


@pytest.fixture(autouse=True)
def reset_numpy_random():
    """Reset numpy random seed before each test for reproducibility."""
    import numpy as np
    np.random.seed(42)  # Fixed seed for reproducible tests
    yield
    # Reset to None after test (use system time)
    np.random.seed(None)
