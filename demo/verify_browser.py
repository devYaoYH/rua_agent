"""Exercise the chat interface against the hosted agent and record review screenshots."""

import asyncio
import json
import math
import time
from pathlib import Path

from playwright.async_api import async_playwright

ROOT = Path(__file__).resolve().parents[1]
OUT = ROOT / "runs" / "demo-scoop-lab"
CHROME = (
    Path.home()
    / "Library/Caches/ms-playwright/chromium-1208/chrome-mac-arm64/Google Chrome for Testing.app/Contents/MacOS/Google Chrome for Testing"
)


async def main():
    errors = []
    async with async_playwright() as playwright:
        browser = await playwright.chromium.launch(
            headless=True, executable_path=str(CHROME)
        )
        context = await browser.new_context(
            viewport={"width": 1512, "height": 1000}, device_scale_factor=1
        )
        page = await context.new_page()
        page.on("pageerror", lambda error: errors.append(str(error)))
        await page.goto("http://127.0.0.1:8787", wait_until="networkidle")
        await page.wait_for_function(
            "document.getElementById('connection').textContent.includes('connected')"
        )
        await page.screenshot(path=str(OUT / "workspace.png"), full_page=True)
        print("Workspace loaded", flush=True)

        async def send(text):
            await page.get_by_label("Message Antigravity", exact=True).fill(text)
            async with page.expect_response(
                lambda response: response.url.endswith("/api/chat")
            ) as sent:
                await page.get_by_role(
                    "button", name="Send message", exact=True
                ).click()
            assert (await sent.value).status == 202
            started = time.monotonic()
            last = ""
            while time.monotonic() - started < 900:
                state = await (
                    await context.request.get("http://127.0.0.1:8787/api/state")
                ).json()
                event = next(
                    (
                        e
                        for e in reversed(state["events"])
                        if e["kind"] in ("tool_started", "tool_completed")
                    ),
                    {},
                )
                label = event.get("name", state["status"])
                if label != last:
                    print("Agent", label, flush=True)
                    last = label
                if not state["busy"]:
                    if state["status"] == "error":
                        raise RuntimeError(state["messages"][-1]["text"])
                    return state
                await page.wait_for_timeout(1500)
            raise TimeoutError("Hosted demo turn timed out")

        initial = await (
            await context.request.get("http://127.0.0.1:8787/api/state")
        ).json()
        reset = (
            "Reset to a fresh mock capture first. " if initial["submissions"] else ""
        )
        state = await send(
            reset
            + "Pick up the scoop from the table and hold it 80 mm above the surface. Plan the full approach, open, descend, grasp, lift and hold sequence. Show me the rehearsal for review."
        )
        assert state["submissions"], state["messages"][-1]
        pickup = state["submissions"][-1]
        assert len(pickup["waypoints"]) >= 10 and pickup["inspected"]
        assert pickup["duration_s"] > 15
        await page.wait_for_timeout(1600)
        await page.get_by_label("Trajectory time", exact=True).press("End")
        await page.wait_for_timeout(500)
        await page.screenshot(path=str(OUT / "pickup-review.png"), full_page=True)
        print("Pickup review ready", pickup["id"], pickup["duration_s"], flush=True)

        state = await send(
            "Run the latest inspected pickup trajectory through the mock execution harness and report the measured result."
        )
        assert state["submissions"][-1]["outcome"] == "completed"
        await page.wait_for_timeout(1200)
        await page.screenshot(path=str(OUT / "execution.png"), full_page=True)
        print("Mock execution completed", flush=True)

        state = await send(
            "From the current simulated pose while holding the scoop, plan a 20 mm leftward free-space reach. Run it with an injected drift, then replan from the stopped state to the original absolute destination and present the replacement for review. Keep holding the scoop."
        )
        assert any(s["outcome"] == "drift_stop" for s in state["submissions"])
        assert state["submissions"][-1]["inspected"]
        assert state["submissions"][-1]["outcome"] is None
        await page.wait_for_timeout(1600)
        await page.screenshot(path=str(OUT / "drift-recovery.png"), full_page=True)
        stopped = next(
            s for s in reversed(state["submissions"]) if s["outcome"] == "drift_stop"
        )
        replacement = state["submissions"][-1]
        assert (
            math.dist(
                stopped["waypoints"][-1]["target_m"],
                replacement["waypoints"][-1]["target_m"],
            )
            < 1e-6
        )
        state = await send(
            "I reviewed replacement "
            + replacement["id"]
            + ". Resume that replacement through the mock execution harness while continuing to hold the scoop, and verify completion."
        )
        assert state["submissions"][-1]["outcome"] == "completed"
        assert not errors, errors
        (OUT / "browser-verification.json").write_text(
            json.dumps(
                {
                    "page_errors": errors,
                    "provider": state["provider"],
                    "pickup": pickup["id"],
                    "pickup_duration_s": pickup["duration_s"],
                    "submission_count": len(state["submissions"]),
                    "drift_stop": True,
                    "replacement": state["submissions"][-1]["id"],
                    "replacement_execution": "completed",
                    "absolute_goal_preserved": True,
                    "screenshots": [
                        "workspace.png",
                        "pickup-review.png",
                        "execution.png",
                        "drift-recovery.png",
                    ],
                },
                indent=2,
            )
        )
        print("Browser flow verified", state["session"], flush=True)
        await browser.close()


if __name__ == "__main__":
    asyncio.run(main())
