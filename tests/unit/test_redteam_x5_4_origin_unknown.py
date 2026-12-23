"""No manoeuvre starts while home cannot be placed in the local frame (X5-4)."""

from __future__ import annotations

import pytest

from gcs_helpers import fast_stack
from x500_companion.sim.loopback import mavlink2


@pytest.mark.parametrize("missing", [mavlink2.MAVLINK_MSG_ID_HOME_POSITION, mavlink2.MAVLINK_MSG_ID_GPS_GLOBAL_ORIGIN])
@pytest.mark.parametrize("command", ["safe_land", "gps_kill", "orbit"])
def test_manoeuvres_wait_for_home_and_origin(tmp_path, missing, command):
    stack = fast_stack(tmp_path / "session")
    original = stack.sim._send_message
    gate = {"open": False}
    stack.sim._send_message = lambda mid: original(mid) if gate["open"] or mid != missing else None
    stack.airborne(0.0, 0.0, 6.0)
    result = stack.orch.command(command)
    assert result["ok"] is False and "HOME_UNKNOWN" in result["message"]
    fence = [i for i in stack.orch.snapshot()["preflight"]["items"] if i["id"] == "geofence"][0]
    assert fence["status"] == "bad"
    gate["open"] = True
    stack.run(5.0)
    assert stack.orch.command(command)["ok"]
