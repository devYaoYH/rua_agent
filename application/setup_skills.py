"""Expose the pinned plugin and wheel's seven canonical skills to local harnesses."""

import os
from pathlib import Path

import mujoco

ROOT = Path(__file__).resolve().parents[1]
PLUGIN = ROOT / "vendor/robotics-antigravity-plugin/plugins/robotics"


def link(source, target):
    target.parent.mkdir(parents=True, exist_ok=True)
    if target.resolve() != source.resolve():
        target.symlink_to(
            os.path.relpath(source, target.parent), target_is_directory=True
        )


def main():
    if not (PLUGIN / "plugin.json").is_file():
        raise SystemExit("Initialize the robotics plugin submodule first")
    link(PLUGIN, ROOT / ".agents/plugins/robotics")
    paths = [
        *ROOT.joinpath("integrations/skills").glob("*/SKILL.md"),
        *PLUGIN.joinpath("skills").glob("*/SKILL.md"),
        *(Path(mujoco.__file__).parent / "doc/skills").glob("*/SKILL.md"),
    ]
    installed = set()
    for skill in paths:
        name = next(
            line[6:].strip()
            for line in skill.read_text().splitlines()
            if line.startswith("name: ")
        )
        link(skill.parent, ROOT / ".agents/skills" / name)
        installed.add(name)
    for name in (
        "mujoco-python",
        "mujoco-spec-editing",
        "mujoco-rendering",
        "motion-planning",
    ):
        if name not in installed:
            raise SystemExit(f"Required skill missing: {name}")
    print(f"{len(installed)} project skills installed")


if __name__ == "__main__":
    main()
