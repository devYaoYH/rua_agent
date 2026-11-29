"""Check motion admission with the installed SDK's real feedback models."""

import asyncio
import math
import time
import unittest
from types import SimpleNamespace
from unittest.mock import AsyncMock

from hebbian_rua.client.contract.station_api import ArmState

from web_controls.service import Controller, PanelError, number
from web_controls.panel import Handler


def feedback(age=0, **changes):
    values = dict(
        arm="arm", controller="ik", interlocks=[], measured_joint_efforts=[0.0] * 5,
        measured_joint_velocities=[0.0] * 5, measured_joints=[0.0] * 5,
        mode="disabled", revision=7,
        sampled_unix_nano=str(int((time.time() - age) * 1e9)),
    )
    values.update(changes)
    return ArmState.model_validate(values)


class AdmissionTests(unittest.IsolatedAsyncioTestCase):
    async def controller(self, arm):
        controller = Controller("unused")
        controller.station = SimpleNamespace(state=AsyncMock(return_value=SimpleNamespace(arms=[arm])))
        return controller

    async def test_real_sdk_timestamp_allows_fresh_feedback(self):
        arm = feedback()
        controller = await self.controller(arm)
        self.assertIs(await controller.fresh_arm({"revision": 7}), arm)

    async def test_stale_feedback_refused(self):
        controller = await self.controller(feedback(age=2))
        with self.assertRaisesRegex(PanelError, "stale"):
            await controller.fresh_arm({"revision": 7})

    async def test_revision_change_refused(self):
        controller = await self.controller(feedback())
        with self.assertRaisesRegex(PanelError, "state changed"):
            await controller.fresh_arm({"revision": 6})

    async def test_fault_refused(self):
        controller = await self.controller(feedback(fault="over_temperature"))
        with self.assertRaisesRegex(PanelError, "over_temperature"):
            await controller.fresh_arm({"revision": 7})

    async def test_missing_feedback_refused(self):
        controller = await self.controller(feedback(measured_joints=[]))
        with self.assertRaisesRegex(PanelError, "Incomplete"):
            await controller.fresh_arm({"revision": 7})

    async def test_jog_requires_operator_lease(self):
        controller = await self.controller(feedback(mode="holding"))
        with self.assertRaisesRegex(PanelError, "Enable control"):
            await controller.action({"action": "jog", "revision": 7, "joint": 0, "delta": 1, "speed": 5}, "test-session")

    async def test_stop_cancels_enable_awaiting_feedback(self):
        started, resume = asyncio.Event(), asyncio.Event()
        arm = feedback()
        async def state():
            started.set()
            await resume.wait()
            return SimpleNamespace(arms=[arm])
        controller = await self.controller(arm)
        controller.station.state = state
        task = asyncio.create_task(controller.action({"action": "enable", "revision": 7}, "test-session"))
        await started.wait()
        controller.generation += 1
        resume.set()
        with self.assertRaisesRegex(PanelError, "Canceled by Stop"):
            await task

    def test_motion_input_bounds(self):
        for value in [math.nan, math.inf, True, "5", 6, -6]:
            with self.subTest(value=value), self.assertRaises(PanelError):
                number({"delta": value}, "delta", -5, 5)
        self.assertEqual(number({"delta": 1}, "delta", -5, 5), 1)


class NetworkBoundaryTests(unittest.TestCase):
    def test_only_the_connection_destination_is_an_allowed_host(self):
        for destination in ("127.0.0.1", "192.168.1.42"):
            handler = Handler.__new__(Handler)
            handler.server = SimpleNamespace(server_port=8788)
            handler.connection = SimpleNamespace(getsockname=lambda: (destination, 8788))
            handler.headers = {"Host": f"{destination}:8788"}
            self.assertTrue(handler.allowed())
            for host in ("attacker.example:8788", f"{destination}:80", "127.0.0.1:8788@attacker.example"):
                handler.headers = {"Host": host}
                self.assertFalse(handler.allowed())


if __name__ == "__main__":
    unittest.main()
