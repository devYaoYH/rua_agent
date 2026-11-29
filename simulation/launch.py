"""Start either half of the local RUA simulator using the same asset and socket paths."""

import argparse
import hashlib
import os
import sys
import signal
import subprocess
import time
from tempfile import TemporaryDirectory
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
        raise SystemExit(
            "Select one saved arm using SO101_SETUP_DIRECTORY and SO101_SERIAL"
        )
    return arms[0]


def prepare_configuration(work, selection):
    """Ask RUA to resolve the mirrored limits even when no plant is running."""
    output = work / "arm.json"
    if output.is_file():
        return
    with TemporaryDirectory(dir="/tmp", prefix="rua-") as tmp:
        directory = Path(tmp)
        process = subprocess.Popen(
            [
                str(FIXTURE / ".venv/bin/rua"),
                "serve",
                "--local-only-no-remote-cameras",
                "--http-address",
                "127.0.0.1:0",
                "--media-address",
                "127.0.0.1:0",
                "--profile",
                str(FIXTURE / "profiles/single.toml"),
                "--work-directory",
                tmp,
                "--simulator-connect-seconds",
                "120",
                *selection,
            ],
            cwd=directory,
            start_new_session=True,
        )
        try:
            deadline = time.monotonic() + 20
            while not (directory / "arm.plant.sock").exists():
                if process.poll() is not None or time.monotonic() >= deadline:
                    raise RuntimeError(
                        "RUA could not prepare the simulated arm configuration"
                    )
                time.sleep(0.05)
            staged = work / f"arm-{os.getpid()}.tmp"
            staged.write_bytes((directory / "arm.json").read_bytes())
            staged.replace(output)
        finally:
            if process.poll() is None:
                os.killpg(process.pid, signal.SIGTERM)
            try:
                process.wait(timeout=5)
            except subprocess.TimeoutExpired:
                os.killpg(process.pid, signal.SIGKILL)
                process.wait()


def main():
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument("component", choices=["station", "plant", "prepare"])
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
        selection = [
            "--so101-config-directory",
            str(arm.parents[1]),
            "--so101-serial",
            arm.name,
        ]
        print(f"Mirroring five calibrated arm joints from {arm}", flush=True)
    else:
        print("Using nominal SO-101 arm joint limits", flush=True)
    work = ROOT / "runs" / name
    work.mkdir(parents=True, exist_ok=True)
    if args.component == "prepare":
        prepare_configuration(work, selection)
        return
    os.chdir(work)
    if args.component == "station":
        command = [
            str(FIXTURE / ".venv/bin/rua"),
            "serve",
            "--local-only-no-remote-cameras",
            "--http-address",
            "127.0.0.1:8892",
            "--media-address",
            "127.0.0.1:8881",
            "--profile",
            str(FIXTURE / "profiles/single.toml"),
            "--work-directory",
            str(work),
            "--simulator-connect-seconds",
            "120",
            *selection,
        ]
    else:
        command = [
            sys.executable,
            str(FIXTURE / "run.py"),
            "--socket-directory",
            str(work),
        ]
    os.execv(command[0], command)


if __name__ == "__main__":
    main()
