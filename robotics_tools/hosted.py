"""Use hosted Antigravity as the central agent for the shared local tool catalog."""

import argparse
import asyncio
import contextlib
import json
import os
import sys
import time

from robotics_tools import tracing

from dotenv import load_dotenv
from google import genai

from application.contracts import ROOT
from robotics_tools.catalog import call, definitions

from application.antigravity import AGENT, agent_config


def function_parameters(schema, references=None):
    """Expand local JSON schemas into the hosted function parameter dialect."""
    references = references if references is not None else schema.get("$defs", {})
    if "$ref" in schema:
        return function_parameters(
            references[schema["$ref"].split("/")[-1]], references
        )
    result = {}
    for key, value in schema.items():
        if key in {"$defs", "title", "default", "additionalProperties"}:
            continue
        if key == "prefixItems":
            choices = [function_parameters(item, references) for item in value]
            result["items"] = (
                choices[0]
                if all(item == choices[0] for item in choices)
                else {"anyOf": choices}
            )
        elif key == "properties":
            result[key] = {
                name: function_parameters(item, references)
                for name, item in value.items()
            }
        elif isinstance(value, dict):
            result[key] = function_parameters(value, references)
        elif isinstance(value, list):
            result[key] = [
                function_parameters(item, references)
                if isinstance(item, dict)
                else item
                for item in value
            ]
        else:
            result[key] = value
    return result


def function_tools():
    return [
        {
            "type": "function",
            "name": tool["name"],
            "description": tool["description"],
            "parameters": function_parameters(tool["inputSchema"]),
        }
        for tool in definitions()
    ]


def pending_calls(interaction):
    executed = {
        step.call_id for step in interaction.steps if step.type == "function_result"
    }
    return [
        step
        for step in interaction.steps
        if step.type == "function_call" and step.id not in executed
    ]


def function_result(name, call_id, response):
    """Keep camera content inside its matching function result for Interactions."""
    payload = dict(response)
    result = dict(payload.get("result", {}))
    image = result.pop("image", None)
    payload["result"] = result
    content = payload
    if image:
        content = [
            {"type": "text", "text": json.dumps(payload)},
            {"type": "image", "data": image["data"], "mime_type": image["mimeType"]},
        ]
    return {"type": "function_result", "name": name, "call_id": call_id, "result": content}


async def run(client, goal, max_turns=24):
    tools = function_tools()
    instructions = (ROOT / "integrations/AGENT.md").read_text()
    request = {
        "agent": AGENT,
        "agent_config": agent_config(),
        "environment": "remote",
        "tools": tools,
        "input": f"{instructions}\nUser request\n{goal}",
        "timeout": 180,
    }
    for _ in range(max_turns):
        started = time.perf_counter()
        tracing.record("hosted_turn_started", phase="antigravity")
        try:
            interaction = await asyncio.to_thread(client.interactions.create, **request)
        except BaseException as exc:
            tracing.record(
                "hosted_turn_failed",
                phase="antigravity",
                duration_s=time.perf_counter() - started,
                summary=str(exc),
            )
            raise
        details = (
            interaction.model_dump(mode="json")
            if hasattr(interaction, "model_dump")
            else {"status": interaction.status}
        )
        tracing.record(
            "hosted_turn_completed",
            phase="antigravity",
            duration_s=time.perf_counter() - started,
            response=details,
        )
        if interaction.status != "requires_action":
            if interaction.status != "completed":
                raise RuntimeError(
                    f"Antigravity interaction {interaction.id} ended with {interaction.status}"
                )
            return interaction.output_text
        calls = pending_calls(interaction)
        if not calls:
            raise RuntimeError(
                f"Antigravity interaction {interaction.id} has no pending local calls"
            )
        results = []
        for step in calls:
            arguments = (
                json.loads(step.arguments)
                if isinstance(step.arguments, str)
                else step.arguments
            )
            print(f"Calling {step.name}", file=sys.stderr, flush=True)
            response = await call(step.name, arguments)
            results.append(function_result(step.name, step.id, response))
        request = {
            "agent": AGENT,
            "agent_config": agent_config(),
            "environment": interaction.environment_id,
            "tools": tools,
            "previous_interaction_id": interaction.id,
            "input": results,
            "timeout": 180,
        }
    raise RuntimeError("Agent reached the configured turn limit")


def main():
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument("goal")
    parser.add_argument("--max-turns", type=int, default=24)
    args = parser.parse_args()
    if args.max_turns < 1:
        parser.error("--max-turns must be positive")
    load_dotenv(ROOT / ".env")
    key = os.environ.get("GEMINI_API_KEY")
    if not key:
        parser.error("Set GEMINI_API_KEY in the environment or private .env")
    with genai.Client(api_key=key, http_options={"api_version": "v1beta"}) as client:
        with contextlib.redirect_stdout(sys.stderr):
            output = asyncio.run(run(client, args.goal, args.max_turns))
        print(output or "")


if __name__ == "__main__":
    main()
