"""Read-only RUA connection/configuration inspection; never enables motors."""
import asyncio
import json
from pathlib import Path
import socket
import subprocess

from hebbian_rua import StationClient

ROOT = Path(__file__).resolve().parents[2]
OUT = ROOT / "hardware/local/so101-wrist"
RUA = ROOT / "vendor/rua/examples/mujoco_sim/.venv/bin/rua"
SERIAL = "5B7B015191"
PORT = f"/dev/cu.usbmodem{SERIAL}1"


async def read_station():
    async with asyncio.timeout(5):
        async with StationClient(server="http://127.0.0.1:8792") as station:
            state = await station.state()
            (OUT / "station-before-handeye.json").write_text(state.model_dump_json(indent=2))
            print(state.model_dump_json(indent=2))


def main():
    try:
        with socket.create_connection(("127.0.0.1", 8792), timeout=1):
            pass
    except OSError:
        print("Physical station is not listening on 8792.", flush=True)
    else:
        asyncio.run(read_station())
        return
    owners = subprocess.run(["/usr/sbin/lsof", "-F", "pc", "--", PORT], capture_output=True, text=True, timeout=5)
    if owners.returncode not in (0, 1) or owners.stdout.strip():
        print("Serial port inspection:", owners.stdout, owners.stderr, flush=True)
        raise SystemExit("Will not open a busy or unverified serial port.")
    result = subprocess.run([
        str(RUA), "config", "--profile", "auto", "--arm", "arm",
        "--so101-config-directory", str(ROOT / "so101-5B7B015191-calibration-20261129-125120"),
        "--so101-serial", SERIAL,
    ], capture_output=True, text=True, timeout=20)
    if result.returncode:
        raise SystemExit(result.stderr)
    config = json.loads(result.stdout)
    target = OUT / "arm-native.json"
    target.write_text(json.dumps(config, indent=2) + "\n")
    print("Resolved native RUA configuration:", target, flush=True)
    print("Feetech config:", json.dumps(config.get("feetech"), indent=2), flush=True)
    print("Calibrated limits:", config["lower_limits"], config["upper_limits"], flush=True)
    result = subprocess.run([str(RUA), "check-arm", "--config", str(target)], capture_output=True, text=True, timeout=20)
    (OUT / "check-arm.stdout.txt").write_text(result.stdout)
    (OUT / "check-arm.stderr.txt").write_text(result.stderr)
    print(result.stdout, result.stderr, flush=True)
    print("Read-only check exit:", result.returncode, flush=True)


if __name__ == "__main__":
    main()
