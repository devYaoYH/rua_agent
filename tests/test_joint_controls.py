"""Boundary and stop behavior for direct RUA controls."""

import unittest
from types import SimpleNamespace
from unittest.mock import AsyncMock

from application.orchestrator import Application
from hardware.execute import StopUnconfirmed
from robotics_tools.catalog import GripperInput, JointJogInput
from robotics_tools.joints import stop


class ControlBoundaryTests(unittest.IsolatedAsyncioTestCase):
    async def test_application_rejects_hardware_for_agent_control_calls(self):
        app = Application.__new__(Application)
        app.mcp = SimpleNamespace(invoke=AsyncMock())
        result = await app.invoke("robotics_jog_joint", {"target": "hardware"})
        self.assertFalse(result["ok"])
        app.mcp.invoke.assert_not_awaited()

    async def test_unconfirmed_stop_is_an_explicit_failure(self):
        station = SimpleNamespace(arm=lambda _: SimpleNamespace(stop=AsyncMock(return_value=SimpleNamespace(completed=False, detail="unconfirmed"))))
        with self.assertRaises(StopUnconfirmed):
            await stop(station)

    def test_inputs_reject_nonfinite_speed_and_invalid_channels(self):
        for args in (
            {"joint": "base", "direction": "positive"},
            {"joint": "wrist_roll", "direction": "positive", "degrees": float("nan")},
            {"joint": "wrist_roll", "direction": "positive", "max_joint_speed": .5},
        ):
            with self.assertRaises(ValueError):
                JointJogInput.model_validate(args)
        with self.assertRaises(ValueError):
            GripperInput(opening=1.1)


if __name__ == "__main__":
    unittest.main()
