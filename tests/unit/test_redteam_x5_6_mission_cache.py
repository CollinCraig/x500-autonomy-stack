"""A mission write that fails half way does not leave the old mission shown as verified (X5-6)."""

from __future__ import annotations

import pytest

from gcs_helpers import box_mission, fast_stack, ground_ready
from x500_companion.linkops import LinkOpError


def test_failed_readback_forgets_the_old_mission(tmp_path, monkeypatch):
    stack = fast_stack(tmp_path / "session")
    ground_ready(stack)
    orch = stack.orch
    assert orch.mission_upload(box_mission(stack, alt_m=5.0))["verified"]

    def no_answer():
        raise LinkOpError("TIMEOUT", "mission download timed out")

    with monkeypatch.context() as patch:
        patch.setattr(orch.mission, "download", no_answer)
        with pytest.raises(LinkOpError):
            orch.mission_upload(box_mission(stack, alt_m=12.0))
    status = orch.mission_status()
    assert status["known"] is False and status["verified"] is False
    assert orch.command("arm")["ok"]
    stack.run(0.5)
    refused = orch.command("mission_start")
    assert refused["ok"] is False and refused["code"] == "NO_MISSION"
    downloaded = orch.mission_download()
    assert downloaded["ok"] and downloaded["items"][1]["alt_m"] == 12.0
