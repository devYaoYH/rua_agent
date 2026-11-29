"""MCP stdio transport for the shared robotics catalog."""

import contextlib
import json
import sys

from mcp import types
from mcp.server import Server
from mcp.server.stdio import stdio_server

from robotics_tools.catalog import call, definitions


async def serve():
    server = Server("rua-robotics")

    @server.list_tools()
    async def list_tools():
        return [types.Tool.model_validate(tool) for tool in definitions()]

    @server.call_tool()
    async def call_tool(name, arguments):
        response = await call(name, arguments)
        image = response.get("result", {}).pop("image", None)
        content = [
            types.TextContent(type="text", text=json.dumps(response, allow_nan=False))
        ]
        if image:
            content.append(types.ImageContent(type="image", **image))
        return types.CallToolResult(
            content=content, structuredContent=response, isError=not response["ok"]
        )

    # Capture the protocol streams before redirecting application progress prints.
    async with stdio_server() as (read_stream, write_stream):
        with contextlib.redirect_stdout(sys.stderr):
            await server.run(
                read_stream, write_stream, server.create_initialization_options()
            )
