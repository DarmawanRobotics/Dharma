"""The scans' status on diagnostics: ERROR whenever every sector is BLOCKED."""

from __future__ import annotations

from diagnostic_msgs.msg import DiagnosticStatus
import numpy as np

from dharma_perception.core.filtering import Obstacles
from dharma_perception.core.pipeline import ScanResult
from dharma_perception.core.sectors import BLOCKED
from dharma_perception.utils.diagnostics import SCANS, scan_status


def result(front, safety, reason: str = '') -> ScanResult:
    """A scan result with the given front and safety ranges."""
    return ScanResult(
        np.array(front, dtype=np.float32),
        np.array(safety, dtype=np.float32),
        Obstacles.empty(),
        blocked_reason=reason,
    )


def test_no_scan_yet_is_an_error():
    """Before the first scan the status is ERROR: nothing says the field is free."""
    found = scan_status(None, safety=True)
    assert found.name == SCANS
    assert found.level == DiagnosticStatus.ERROR
    assert 'no scan' in found.message


def test_every_sector_blocked_is_an_error_naming_the_reason():
    """A blocked result is ERROR, its message the reason the scans are BLOCKED."""
    found = scan_status(result([BLOCKED] * 3, [BLOCKED] * 4, 'lidar rear: MISSING'), True)
    assert found.level == DiagnosticStatus.ERROR
    assert 'lidar rear: MISSING' in found.message


def test_every_sector_unseen_without_a_reason_is_an_error():
    """Every sector BLOCKED by coverage alone (no reason) is ERROR as well."""
    found = scan_status(result([BLOCKED] * 3, [BLOCKED] * 4), True)
    assert found.level == DiagnosticStatus.ERROR
    assert 'every sector BLOCKED' in found.message


def test_some_free_sectors_are_ok_and_count_the_blocked_ones():
    """A scan with free sectors is OK; the values count the BLOCKED sectors."""
    found = scan_status(result([2.0, BLOCKED, 3.0], [BLOCKED, 1.0, 1.0, 1.0]), True)
    assert found.level == DiagnosticStatus.OK
    values = {v.key: v.value for v in found.values}
    assert values['blocked_sectors'] == '2' and values['sectors'] == '7'


def test_without_the_safety_scan_the_front_scan_decides():
    """safety.enabled false: a fully BLOCKED front scan is ERROR whatever the safety ranges."""
    assert scan_status(result([BLOCKED] * 3, [1.0] * 4), False).level == DiagnosticStatus.ERROR
    assert scan_status(result([BLOCKED] * 3, [1.0] * 4), True).level == DiagnosticStatus.OK
