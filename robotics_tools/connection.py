"""A persistent MCP stdio connection shared by the hosted agent and browser controls."""

import asyncio
import json
import os
import threading
from datetime import timedelta

from mcp import ClientSession, StdioServerParameters
from mcp.client.stdio import stdio_client

from application.contracts import ROOT
from robotics_tools.hosted import function_parameters


class MCPConnection:
    def __init__(self, trace_session):
        self.trace_session = trace_session
        self.ready = threading.Event()
        self.error = None
        self.connected = False
        self.definitions = []
        self.thread = threading.Thread(target=self.run, daemon=True)
        self.thread.start()

    def run(self):
        try:
            asyncio.run(self.serve())
        except BaseException as exc:
            self.error = str(exc)
        finally:
            self.connected = False
            self.ready.set()

    async def serve(self):
        self.loop = asyncio.get_running_loop()
        self.shutdown = asyncio.Event()
        parameters = StdioServerParameters(
            command=str(ROOT / "bin/rua-tools"),
            args=["mcp"],
            env={**os.environ, "RUA_TRACE_SESSION": self.trace_session},
        )
        async with stdio_client(parameters) as streams:
            async with ClientSession(*streams) as session:
                await session.initialize()
                self.session = session
                self.definitions = [
                    {
                        "type": "function",
                        "name": tool.name,
                        "description": tool.description,
                        "parameters": function_parameters(tool.inputSchema),
                    }
                    for tool in (await session.list_tools()).tools
                ]
                self.connected = True
                self.ready.set()
                await self.shutdown.wait()

    def wait(self):
        if not self.ready.wait(20) or not self.connected:
            raise RuntimeError(
                f"RUA MCP unavailable: {self.error or 'connection timeout'}"
            )

    async def invoke(self, name, arguments):
        await asyncio.to_thread(self.wait)
        future = asyncio.run_coroutine_threadsafe(
            self.dispatch(name, arguments), self.loop
        )
        return await asyncio.wrap_future(future)

    async def dispatch(self, name, arguments):
        result = await self.session.call_tool(
            name, arguments, read_timeout_seconds=timedelta(minutes=12)
        )
        payload = result.structuredContent
        if payload is None:
            payload = json.loads(
                next(item.text for item in result.content if item.type == "text")
            )
        for item in result.content:
            if item.type == "image":
                payload.setdefault("result", {})["image"] = {
                    "data": item.data,
                    "mimeType": item.mimeType,
                }
        return payload

    def close(self):
        if self.connected:
            self.loop.call_soon_threadsafe(self.shutdown.set)
            self.thread.join(timeout=8)
