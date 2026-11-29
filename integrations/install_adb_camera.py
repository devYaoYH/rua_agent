"""Register the local camera MCP and skill in Codex and Antigravity."""

import argparse
import json
import shutil
import tomllib
from datetime import datetime, timezone
from pathlib import Path

ROOT = Path(__file__).resolve().parents[1]
SKILL = ROOT / "integrations/skills/adb-camera"


def write_config(path, content):
    if path.exists() and path.read_text() == content:
        return
    path.parent.mkdir(parents=True, exist_ok=True)
    mode = path.stat().st_mode & 0o777 if path.exists() else 0o600
    if path.exists():
        stamp = datetime.now(timezone.utc).strftime("%Y%m%dT%H%M%S%fZ")
        backup = path.with_name(path.name + ".backup-" + stamp)
        shutil.copy2(path, backup)
        print(f"Backup: {backup}")
    temporary = path.with_name(path.name + ".adb-camera-tmp")
    temporary.write_text(content)
    temporary.chmod(mode)
    temporary.replace(path)
    print(f"Configured: {path}")


def link_skill(target):
    if target.is_symlink() and target.resolve() == SKILL.resolve():
        return
    if target.exists() or target.is_symlink():
        raise ValueError(f"Refusing to replace existing skill: {target}")
    target.parent.mkdir(parents=True, exist_ok=True)
    target.symlink_to(SKILL, target_is_directory=True)
    print(f"Skill: {target}")


def install(home):
    launcher = str(ROOT / "bin/adb-capture")
    server = {"command": launcher, "args": ["mcp"]}
    executable = shutil.which("adb")
    if executable:
        server["env"] = {"ADB_PATH": executable}
    codex_path = home / ".codex/config.toml"
    codex_text = codex_path.read_text() if codex_path.exists() else ""
    parsed = tomllib.loads(codex_text)
    existing = parsed.get("mcp_servers", {}).get("adb_camera")
    if existing is not None and existing != server:
        raise ValueError(
            f"A different adb_camera server already exists in {codex_path}"
        )
    # Parse all JSON inputs before writing either harness's configuration.
    paths = [home / ".gemini/config/mcp_config.json"]
    legacy = home / ".gemini/antigravity/mcp_config.json"
    if legacy.exists():
        paths.append(legacy)
    updates = []
    for path in paths:
        text = path.read_text() if path.exists() else ""
        data = json.loads(text) if text.strip() else {}
        old = data.setdefault("mcpServers", {}).get("adb_camera")
        if old is not None and old != server:
            raise ValueError(f"A different adb_camera server already exists in {path}")
        data["mcpServers"]["adb_camera"] = server
        updates.append((path, json.dumps(data, indent=2) + "\n"))
    targets = [
        home / ".codex/skills/adb-camera",
        home / ".gemini/config/skills/adb-camera",
    ]
    if legacy.exists():
        targets.append(home / ".gemini/antigravity/skills/adb-camera")
    for target in targets:
        if (
            target.exists() or target.is_symlink()
        ) and target.resolve() != SKILL.resolve():
            raise ValueError(f"Refusing to replace existing skill: {target}")
    if existing is None:
        section = f'\n[mcp_servers.adb_camera]\ncommand = {json.dumps(launcher)}\nargs = ["mcp"]\n'
        if executable:
            section += f"env = {{ ADB_PATH = {json.dumps(executable)} }}\n"
        write_config(codex_path, codex_text.rstrip() + "\n" + section)
    for path, text in updates:
        write_config(path, text)
    for target in targets:
        link_skill(target)
    print(f"Camera launcher: {launcher}")


if __name__ == "__main__":
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument(
        "--home", type=Path, default=Path.home(), help="Harness configuration home"
    )
    args = parser.parse_args()
    install(args.home.expanduser().resolve())
