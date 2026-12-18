"""Explicit H753 run only. CN1 supplies power, with no MCP2515 or pod SWD attached."""
from contextlib import ExitStack
from types import SimpleNamespace

import pytest

from conftest import Node, require_sensors
from test_lifecycle import (
    test_info_identifies_firmware,
    test_uptime_advances,
    test_software_reset_reports_software,
    test_watchdog_recovers_a_hung_node,
)
from test_sensors_faults import test_stuck_readings
from test_sensors_stimulus import test_ramp_read_back_over_time
from test_sensors_i2c import (
    test_bme280_through_env_driver,
    test_bmp280_at_its_alternate_address,
)


# Module-level marks from the source files do not follow imported tests.
pytestmark = pytest.mark.hardware


@pytest.fixture(scope="session")
def wiring():
    return SimpleNamespace(uart_rx=3, uart_tx=4, i2c_scl=2, i2c_sda=1)


@pytest.fixture(scope="session")
def node(benchpod, wiring):
    n = Node(benchpod, wiring)
    n.open()
    try:
        info = n.info()
        print(info)
        assert info.get("board") == "h753", info
        yield n
    finally:
        n.close()


@pytest.fixture
def sensors(benchpod, wiring, node):
    require_sensors(benchpod)
    pins = wiring.i2c_scl, wiring.i2c_sda
    with ExitStack() as cleanup:
        node.env("off")
        cleanup.callback(node.env, "on")
        cleanup.callback(benchpod.disable_pullup, *pins)
        benchpod.enable_pullup(*pins)
        cleanup.callback(benchpod.sensors.stop)
        cleanup.callback(benchpod.sensors.stop_stimulus)
        yield benchpod.sensors
        print(node.env())
