"""Plan and execute a reach sequence on the project's local MuJoCo station."""

import asyncio
import json
import math
from pathlib import Path
from tempfile import mkdtemp

from hebbian_rua import StationClient
from hebbian_rua.client.contract.station_api import ActionSequenceCompleted, ArmMode
from planning.reach import TARGETS, plan_reaches
from control.sequence import compile_sequence

SERVER = "http://127.0.0.1:8892"


async def main():
    async with StationClient(server=SERVER) as station:
        state = await station.state()
        if state.robot != "so101-mujoco" or [arm.arm for arm in state.arms] != ["arm"]:
            raise SystemExit("Expected the single-arm so101-mujoco profile on port 8892")
        arm = station.arm("arm")
        async with station.holding_lease("MuJoCo trajectory rehearsal") as lease:
            if (await arm.state()).mode == ArmMode.disabled:
                enabled = await arm.enable()
                if not enabled.completed:
                    raise SystemExit(f"Simulator enable failed: {enabled.detail}")
            start = await arm.state()
            if start.mode != ArmMode.holding:
                raise SystemExit(f"Expected a holding arm, got {start.mode}")

            source = await plan_reaches(arm)
            artifact = await compile_sequence(station, source)
            runs = Path("runs")
            runs.mkdir(exist_ok=True)
            output = Path(mkdtemp(prefix="rehearsal-", dir=runs))
            print(f"Rehearsal files: {output.resolve()}", flush=True)
            (output / "start.json").write_text(start.model_dump_json(indent=2))
            (output / "sequence.json").write_text(
                source.model_dump_json(indent=2, exclude_none=True)
            )
            execution = await lease.start_compiled_execution(
                artifact.compilation_id, expected_revisions={arm.name: start.revision}
            )
            result = await execution.wait()
            (output / "execution.json").write_text(result.model_dump_json(indent=2))
            if not isinstance(result.phase, ActionSequenceCompleted):
                raise SystemExit(f"Rehearsal stopped: {result.phase}")

            errors_mm = []
            for target, records in zip(TARGETS, result.steps, strict=True):
                (move,) = records
                achieved = move.record.phase.achieved
                if achieved is None or achieved.position is None:
                    raise SystemExit("Completed move has no measured endpoint")
                errors_mm.append(1000 * math.dist(achieved.position, target))
            print(json.dumps({"phase": result.phase.state, "endpoint_errors_mm": errors_mm}))


if __name__ == "__main__":
    asyncio.run(main())
