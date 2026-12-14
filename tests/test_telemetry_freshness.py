import math

import pytest

from risk_rth.planning.telemetry_freshness import fresh_receipt, usable_battery


@pytest.mark.parametrize(
    "stamp,expected",
    [(None, False), (math.nan, False), (6.99, False), (7.0, True), (10.0, True), (10.1, False)],
)
def test_receipt_age(stamp, expected):
    assert fresh_receipt(stamp, 10.0, 3.0) is expected


@pytest.mark.parametrize(
    "connected,soc,faults,powering_off,expected",
    [
        (True, 0.8, 0, False, True),
        (True, 0.0, 0, False, True),
        (False, 0.8, 0, False, False),
        (True, -1.0, 0, False, False),
        (True, math.nan, 0, False, False),
        (True, 1.1, 0, False, False),
        (True, 0.8, 1, False, False),
        (True, 0.8, 0, True, False),
    ],
)
def test_battery_validity(connected, soc, faults, powering_off, expected):
    assert usable_battery(connected, soc, faults, powering_off) is expected
