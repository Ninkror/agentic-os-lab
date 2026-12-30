import json
import shutil
import tempfile
import unittest
from pathlib import Path

from agentic.config import Config, initialize, private_write
from agentic.execution.runtime import task
from agentic.kernel.runtime import Kernel

SOURCE = Path(__file__).resolve().parents[1]
MOTION = {
    "robot.base_move_by",
    "robot.base_rotate_by",
    "robot.base_drive",
    "robot.joint_set_pulses",
    "robot.gripper_set_opening",
    "robot.arm_move_to",
    "robot.arm_move_by",
}


class NewAppsTests(unittest.IsolatedAsyncioTestCase):
    async def asyncSetUp(self):
        self.temp = tempfile.TemporaryDirectory()
        self.addCleanup(self.temp.cleanup)
        self.root = initialize(Path(self.temp.name))
        shutil.copytree(
            SOURCE / "apps",
            self.root / "apps",
            dirs_exist_ok=True,
            ignore=shutil.ignore_patterns("__pycache__"),
        )
        self.config = Config(self.root)
        self.kernel = Kernel(self.config)
        endpoint = await self.kernel.start()
        private_write(self.root / "var/run/kernel.json", json.dumps(endpoint))

    async def asyncTearDown(self):
        await self.kernel.stop()

    async def app(self, name, mode="plan"):
        return await task(
            self.config,
            script="async def main(sdk, apps):\n    return await apps.run("
            + repr(name)
            + ",mode="
            + repr(mode)
            + ")\n",
        )

    async def test_look_plan_is_read_only(self):
        r = await self.app("look_around")
        self.assertTrue(r["ok"], r)
        self.assertEqual(r["result"]["ranges"], ["near", "middle", "far"])
        self.assertEqual(len(r["result"]["steps"]), 10)
        self.assertEqual(r["result"]["remaining_views"], 9)
        self.assertFalse(any(o["capability"] in MOTION for o in r["operations"]))

    async def test_default_camera_views_do_not_require_an_arbitrary_ik_center(self):
        from agentic.sdk.errors import AgenticError

        async def unavailable(**params):
            raise AgenticError("ik_unreachable", "Synthetic unreachable center")

        self.kernel.robot.arm_inverse_kinematics = unavailable
        r = await self.app("look_around")
        self.assertTrue(r["ok"], r)
        for step in r["result"]["steps"]:
            if not step["capture"]:
                continue
            for key in ("2", "3", "4", "5"):
                self.assertEqual(
                    step["pulses"][key],
                    r["result"]["config"][step["range"] + "_joint" + key + "_pulse"],
                )

    async def test_look_execute_restores_arm_and_never_moves_base(self):
        before = dict(self.kernel.robot.pulses)
        r = await self.app("look_around", "execute")
        self.assertTrue(r["ok"], r)
        self.assertEqual(r["result"]["state"], "completed")
        self.assertEqual(len(r["result"]["views"]), 9)
        self.assertEqual(before, self.kernel.robot.pulses)
        self.assertFalse(
            any(
                o["capability"]
                in ("robot.base_move_by", "robot.base_rotate_by", "robot.base_drive")
                for o in r["operations"]
            )
        )

    async def test_observation_fault_does_not_attempt_restore(self):
        from agentic.sdk.errors import AgenticError

        async def fault(**params):
            raise AgenticError("test_fault", "Synthetic actuator fault")

        self.kernel.robot.joint_set_pulses = fault
        r = await self.app("look_around", "execute")
        self.assertFalse(r["ok"])
        self.assertEqual(r["error"]["code"], "test_fault")
        self.assertEqual(
            sum(o["capability"] == "robot.joint_set_pulses" for o in r["operations"]), 1
        )
        files = list((self.root / "var/data/apps/look_around").glob("*.json"))
        self.assertEqual(json.loads(files[0].read_text())["state"], "fault")

    async def test_range_contract_and_resource_policy(self):
        from agentic.kernel.services.robot_resources import RobotResources
        from agentic.sdk.contracts import CONTRACTS
        from agentic.sdk.errors import AgenticError

        scan = await self.kernel.robot.lidar_scan()
        CONTRACTS["robot.lidar_scan"].output(scan)
        with self.assertRaises(AgenticError):
            CONTRACTS["robot.lidar_scan"].output({**scan, "ranges_m": [None]})
        names = {v.name for v in RobotResources().usage("lidar_scan", {}).resources}
        self.assertEqual(names, {"robot.lidar", "ros.tf"})
