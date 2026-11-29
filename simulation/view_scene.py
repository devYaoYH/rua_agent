"""Open a saved episode's compiled model at the captured start pose in the native viewer."""

import argparse
from pathlib import Path

import mujoco.viewer

from application.contracts import Capture
from simulation.agent_rollout import initialize, mj


def main():
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument("episode", type=Path)
    episode = parser.parse_args().episode
    model = mj.MjModel.from_binary_path(str(episode / "scene.mjb"))
    capture = Capture.model_validate_json((episode / "capture.json").read_bytes())
    _, data, *_ = initialize(model, mj.MjData(model), capture)
    mujoco.viewer.launch(model, data)


if __name__ == "__main__":
    main()
