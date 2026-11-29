"""Portable scene and rehearsal contracts. Coordinates use the SO-101 base frame."""

import hashlib
import json
from pathlib import Path
from typing import Annotated, Literal

from pydantic import BaseModel, ConfigDict, Field, FiniteFloat, model_validator

ROOT = Path(__file__).resolve().parents[1]
JOINTS = ["shoulder_pan", "shoulder_lift", "elbow_flex", "wrist_flex", "wrist_roll"]
Vec3 = tuple[FiniteFloat, FiniteFloat, FiniteFloat]
Joints = tuple[FiniteFloat, FiniteFloat, FiniteFloat, FiniteFloat, FiniteFloat]
Length = Annotated[FiniteFloat, Field(gt=0, le=1)]
SPEED = 0.25
START_RAD = 0.035
PATH_RAD = 0.06
TOOL_M = 0.012
JAW_FRACTION = 0.035
CAMERA_CHANGE = 0.10
MARKER_ERROR_PX = 6.0
POSE_FRAME_SKEW_S = 0.12
MAX_AGE_S = 900


def drift_bounds():
    return {
        "start_rad": START_RAD,
        "path_rad": PATH_RAD,
        "tool_m": TOOL_M,
        "jaw_fraction": JAW_FRACTION,
        "camera_tile_change": CAMERA_CHANGE,
        "max_age_s": MAX_AGE_S,
    }


class Contract(BaseModel):
    model_config = ConfigDict(extra="forbid", allow_inf_nan=False)


class Box(Contract):
    name: str = Field(pattern=r"^[a-zA-Z][a-zA-Z0-9_-]{0,39}$")
    kind: Literal["box", "open_tray"] = "box"
    yaw_rad: FiniteFloat = 0
    wall_m: Length | None = None
    center_m: Vec3
    size_m: tuple[Length, Length, Length]  # full extents in object coordinates

    @model_validator(mode="after")
    def walls(self):
        if self.kind == "open_tray":
            if self.wall_m is None or 2 * self.wall_m >= min(self.size_m):
                raise ValueError(
                    "Open trays need a wall thickness smaller than half their smallest dimension"
                )
        elif self.wall_m is not None:
            raise ValueError("wall_m applies to open trays")
        return self


class Scene(Contract):
    table_z_m: FiniteFloat = Field(ge=-0.3, le=0.15)
    obstacles: list[Box] = Field(max_length=32)

    @model_validator(mode="after")
    def unique(self):
        if len({box.name for box in self.obstacles}) != len(self.obstacles):
            raise ValueError("duplicate obstacle name")
        return self


class Landmark(Contract):
    id: int = Field(ge=0, lt=50)
    attached_to: str
    corners_m: tuple[Vec3, Vec3, Vec3, Vec3]


PositivePx = Annotated[FiniteFloat, Field(gt=0)]


class Optics(Contract):
    image_size: tuple[Annotated[int, Field(gt=0)], Annotated[int, Field(gt=0)]]
    focal_px: tuple[PositivePx, PositivePx]
    principal_px: tuple[FiniteFloat, FiniteFloat]
    distortion: tuple[FiniteFloat, FiniteFloat, FiniteFloat, FiniteFloat, FiniteFloat]


class OverviewOptics(Optics):
    camera: str
    camera_in_base_m: Vec3
    camera_to_base_rotvec: Vec3


class WristOptics(Optics):
    camera_in_tool_m: Vec3
    camera_to_tool_rotvec: Vec3
    markers: list[Landmark] = Field(min_length=1, max_length=32)


class Survey(Scene):
    # Normalized rectangle in a FIXED overview camera, covering the relevant static
    # workspace. Keep the moving arm outside this region throughout the route.
    overview: OverviewOptics | None = None
    mount: Literal["fixed", "wrist"]
    wrist: WristOptics | None = None
    watch_roi: tuple[FiniteFloat, FiniteFloat, FiniteFloat, FiniteFloat] = (0, 0, 1, 1)
    camera: str = Field(min_length=1)

    @model_validator(mode="after")
    def valid_roi(self):
        if self.overview and (not self.wrist or self.overview.camera == self.camera):
            raise ValueError("Stereo requires distinct overview and wrist cameras")
        if self.mount == "wrist":
            if not self.wrist:
                raise ValueError("Wrist monitoring needs measured optics and landmarks")
            markers = self.wrist.markers
            if {m.attached_to for m in markers} != {
                "table",
                *(o.name for o in self.obstacles),
            }:
                raise ValueError(
                    "Provide surveyed markers on the table and each obstacle"
                )
            if len(set(m.id for m in markers)) != len(markers):
                raise ValueError("Marker IDs must be unique")
        elif self.wrist or self.camera == "wrist":
            raise ValueError("A fixed-camera survey must name a fixed camera")
        x0, y0, x1, y1 = self.watch_roi
        if not (
            0 <= x0 < x1 <= 1 and 0 <= y0 < y1 <= 1 and (x1 - x0) * (y1 - y0) >= 0.05
        ):
            raise ValueError("watch_roi must cover at least 5% of the camera frame")
        return self


class Reconstruction(Scene):
    uncertainties: list[str] = Field(max_length=40)


class Route(Contract):
    reachable: bool
    reason: str
    targets_m: list[Vec3] = Field(max_length=16)

    @model_validator(mode="after")
    def check_targets(self):
        if self.reachable != bool(self.targets_m):
            raise ValueError("reachable must match whether targets were provided")
        for x, y, z in self.targets_m:
            if not (-0.45 <= x <= 0.45 and -0.45 <= y <= 0.45 and -0.05 <= z <= 0.55):
                raise ValueError("Target outside SO-101 planning workspace")
        return self


class Capture(Contract):
    source: Literal["station", "fixture", "photo"]
    camera: str
    robot: str
    captured_s: FiniteFloat
    joints: Joints
    tool_quaternion: (
        tuple[FiniteFloat, FiniteFloat, FiniteFloat, FiniteFloat] | None
    ) = None
    overview_camera: str | None = None
    overview_captured_s: FiniteFloat | None = None
    jaw: FiniteFloat = Field(ge=0, le=1)
    tool_m: Vec3
    config_sha256: str
    calibration_sha256: str
    station_configuration: str | None = None


def digest(data):
    return hashlib.sha256(data).hexdigest()


def save(path, value):
    data = value.model_dump(mode="json") if isinstance(value, BaseModel) else value
    path.write_text(json.dumps(data, indent=2, allow_nan=False) + "\n")


def calibration():
    from simulation.launch import arm_setup

    arm = arm_setup()
    if not arm:
        return "", ""
    return arm.name, digest(
        (arm / "setup.toml").read_bytes() + (arm / "calibration.json").read_bytes()
    )


def calibrated_config():
    _, version = calibration()
    path = ROOT / "runs" / (version[:12] or "nominal") / "arm.json"
    if not path.is_file():
        raise ValueError(
            "Run make station once to materialize the matching simulator configuration"
        )
    return path


def verified_scene(scene, survey):
    if (
        not survey
        or scene.uncertainties
        or abs(scene.table_z_m - survey.table_z_m) > 0.005
    ):
        return False
    measured = {box.name: box for box in survey.obstacles}
    if measured.keys() != {box.name for box in scene.obstacles}:
        return False
    for box in scene.obstacles:
        other = measured[box.name]
        if (
            box.kind != other.kind
            or box.wall_m != other.wall_m
            or abs(box.yaw_rad - other.yaw_rad) > 0.015
        ):
            return False
        if (
            max(
                abs(a - b)
                for a, b in zip(
                    box.center_m + box.size_m, other.center_m + other.size_m
                )
            )
            > 0.005
        ):
            return False
    return True
