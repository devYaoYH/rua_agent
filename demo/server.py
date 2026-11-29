"""Retired workspace entry point. The operator console is the single web app."""

if __name__ == "__main__":
    raise SystemExit(
        "The separate workspace has been retired. Start the operator console instead:\n"
        "  .venv/bin/python -m web_controls --wrist-control hardware --port 8788\n"
        "Use --host 0.0.0.0 for LAN access."
    )
