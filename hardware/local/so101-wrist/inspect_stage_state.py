"""Read current station arm state after an interrupted stage report write."""

import asyncio
import json
from hebbian_rua.client.station_client import StationClient


async def main():
    async with StationClient("http://127.0.0.1:8792") as station:
        await station.connect()
        state = await station.state()
        print(json.dumps(state.model_dump(mode="json"), indent=2))


if __name__ == "__main__":
    asyncio.run(main())
