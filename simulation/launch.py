"""Start either half of the local RUA simulator using the same asset and socket paths."""

import argparse
import hashlib
import os
import sys
from pathlib import Path

ROOT = Path(__file__).resolve().parents[1]
FIXTURE = ROOT / "vendor/rua/examples/mujoco_sim"


def arm_setup():
    directory = os.environ.get("SO101_SETUP_DIRECTORY")
    serial = os.environ.get("SO101_SERIAL")
    if directory:
        bundles = [Path(directory).expanduser().resolve()]
    else:
        bundles = sorted(ROOT.glob("so101-*-calibration-*"))
    if not bundles and not serial:
        return None
    arms = [
        arm
        for bundle in bundles
        for arm in (bundle / "arms").glob("*")
        if arm.is_dir() and (serial is None or arm.name == serial)
    ]
    if len(arms) != 1:
        raise SystemExit("Select one saved arm using SO101_SETUP_DIRECTORY and SO101_SERIAL")
    return arms[0]


def main():
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument("component", choices=["station", "plant"])
    args = parser.parse_args()
    arm = arm_setup()
    selection = []
    name = "nominal"
    if arm is not None:
        # RUA caches mirrored calibration in its work directory. Isolate each revision.
        digest = hashlib.sha256()
        for filename in ("setup.toml", "calibration.json"):
            digest.update((arm / filename).read_bytes())
        name = digest.hexdigest()[:12]
        selection = ["--so101-config-directory", str(arm.parents[1]), "--so101-serial", arm.name]
        print(f"Mirroring five calibrated arm joints from {arm}", flush=True)
    else:
        print("Using nominal SO-101 arm joint limits", flush=True)
    work = ROOT / "runs" / name
    work.mkdir(parents=True, exist_ok=True)
    os.chdir(work)
    if args.component == "station":
        command = [
            str(FIXTURE / ".venv/bin/rua"), "serve", "--local-only-no-remote-cameras",
            "--http-address", "127.0.0.1:8892", "--media-address", "127.0.0.1:8881",
            "--profile", str(FIXTURE / "profiles/single.toml"),
            "--work-directory", str(work), "--simulator-connect-seconds", "120",
            *selection,
        ]
    else:
        command = [sys.executable, str(FIXTURE / "run.py"), "--socket-directory", str(work)]
    os.execv(command[0], command)


if __name__ == "__main__":
    main()
