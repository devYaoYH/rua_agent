"""Serve the reusable mesh workspace as an actual RUA MuJoCo plant."""

import io

from PIL import Image

from application.contracts import calibrated_config
from simulation.mock_scene import build_mock
from simulation.agent_rollout import (
    ArmConfig,
    MujocoSettings,
    command_delay_seconds,
    mj,
)
from camera_server import CAMERA_SOCKET_NAME, CameraServer
from sim_plant import PlantArm, serve_plants


def main():
    directory = calibrated_config().parent
    config = ArmConfig.model_validate_json(calibrated_config().read_bytes())
    model, data, _, _ = build_mock()
    view = mj.MjvCamera()
    view.lookat[:] = [0.22, 0.015, 0.11]
    view.distance, view.azimuth, view.elevation = 0.95, 130, -30
    views = {"overview": view, "wrist": "arm_wrist"}
    renderer = None

    def render(camera):
        nonlocal renderer
        if renderer is None:
            renderer = mj.Renderer(model, 320, 480)
        renderer.update_scene(data, camera=views[camera])
        image = io.BytesIO()
        Image.fromarray(renderer.render()).save(image, format="JPEG", quality=85)
        return image.getvalue()

    cameras = CameraServer(directory / CAMERA_SOCKET_NAME, list(views), render)
    names = [f"arm_{joint}" for joint in config.station.joint_names]
    settings = MujocoSettings()
    arm = PlantArm(
        joint_names=names,
        controller_joint_names=config.driven_joints,
        actuator_names=names,
        gripper_joint="arm_gripper",
        gripper_actuator="arm_gripper",
        effort_per_newton_metre=config.simulation_model.effort_per_newton_metre(
            settings.rated_actuator_force
        ),
        command_delay_seconds=command_delay_seconds(model, "arm"),
        step_timeout_seconds=config.sim_plant.reply_timeout_seconds,
    )
    try:
        serve_plants(
            model, data, {"arm": arm}, directory, after_step=cameras.serve_pending
        )
    finally:
        cameras.close()
        if renderer is not None:
            renderer.close()


if __name__ == "__main__":
    main()
