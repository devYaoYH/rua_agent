"""Give the upstream source fixture access to the geometry shipped in its wheel."""

import shutil
import sys
from pathlib import Path

RUA = Path(__file__).resolve().parents[1] / "vendor/rua"
sys.path.insert(0, str(RUA / "tooling"))
sys.path.insert(0, str(RUA / "examples/mujoco_sim"))

from rua_dev.robot_assets import RobotAssetSource
from so101_model import So101MujocoModelPin, prepare_so101_mujoco_model


def main():
    source = RobotAssetSource.load(RUA / "robots/so101-assets.toml")
    installed = Path(sys.prefix) / "share/hebbian-rua/robots/so101"
    destination = RUA / "robots/so101"
    if not source.matches(destination):
        if not source.matches(installed):
            raise SystemExit("Installed wheel geometry does not match the fixture asset pin")
        shutil.copytree(installed, destination, dirs_exist_ok=True)
    print(prepare_so101_mujoco_model(So101MujocoModelPin.load()))


if __name__ == "__main__":
    main()
