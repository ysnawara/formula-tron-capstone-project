# Formula-Tron Test Suite

Comprehensive unit and integration tests for the Formula-Tron autonomous racing system.

## Running Tests

### Run All Tests
```bash
cd ~/f1tenth_ws
colcon test --packages-select formula_tron
colcon test-result --verbose
```

### Run Specific Test File
```bash
cd ~/f1tenth_ws
source install/setup.bash
pytest src/formula_tron/test/test_lane_detection.py -v
```

### Run with Coverage
```bash
cd ~/f1tenth_ws
source install/setup.bash
pytest src/formula_tron/test/ --cov=formula_tron --cov-report=html
# Open htmlcov/index.html in browser
```

## Test Structure

- `test_lane_detection.py` - Tests for lane detection algorithms (SIMPLE mode)
- `test_safety.py` - Tests for safety validators, watchdog timers, and smoothing
- `test_vesc_sim_bridge.py` - Tests for VESC to simulation bridge conversion
- `test_config.py` - Tests for configuration parameter validation

## Writing New Tests

1. Create test file: `test/test_<module_name>.py`
2. Import pytest and the module to test
3. Create test class: `class Test<ClassName>:`
4. Write test methods: `def test_<functionality>(self):`
5. Use fixtures for setup/teardown

Example:
```python
import pytest
from formula_tron.utils.safety import SafetyValidator

class TestSafetyValidator:
    def test_validate_frame_valid(self):
        frame = np.zeros((480, 640, 3), dtype=np.uint8)
        assert SafetyValidator.validate_frame(frame) is True
```

## Continuous Integration

Tests run automatically on:
- Package build (`colcon build`)
- Before simulation launch (recommended)
- CI/CD pipelines
