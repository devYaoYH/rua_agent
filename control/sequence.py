"""Compile station-native RUA source against the station that will execute it."""

from hebbian_rua import StationClient
from hebbian_rua.client.contract.station_api import ActionSequenceRequest, ProgramCompiled


async def compile_sequence(station: StationClient, source: ActionSequenceRequest):
    outcome = await station.compile_action_sequence(source)
    if not isinstance(outcome, ProgramCompiled):
        raise ValueError(f"RUA rejected the sequence: {outcome.diagnostics}")
    return outcome.artifact
