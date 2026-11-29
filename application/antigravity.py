"""Hosted robotics runtime shared by planning, reconstruction and tool continuations."""

AGENT = "antigravity-preview-09-2026"
MODEL = "gemini-4-neon"


def agent_config():
    return {"type": "antigravity", "model": MODEL}
