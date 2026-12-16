"""Request bodies of the ground station API.

These models are the source of the request schemas in docs/ipad-api-schema.json.
Limits that depend on the vehicle (geofence, altitude, speed) are not checked
here. The mission validator and the safety envelope check them and answer with
a structured error, so the console can show which item is wrong and why.
"""

from __future__ import annotations

from typing import Literal

from pydantic import BaseModel, ConfigDict, Field, StrictFloat, StrictInt

MissionCommand = Literal[
    "TAKEOFF", "WAYPOINT", "LOITER_TURNS", "LOITER_TIME", "ROI", "DO_CHANGE_SPEED", "RTL", "LAND"
]
BatteryProfileName = Literal["battery_zeee_lipo", "battery_auline_liion"]


class ApiModel(BaseModel):
    model_config = ConfigDict(extra="forbid", allow_inf_nan=False)


class GotoRequest(ApiModel):
    """Tap-to-GoTo target. Refused with HTTP 400 when it is outside the envelope."""

    lat: float = Field(description="Target latitude, degrees")
    lon: float = Field(description="Target longitude, degrees")
    alt_m: float | None = Field(default=None, description="Height above home, m. Default: the GoTo default altitude")
    speed_ms: float | None = Field(default=None, description="Ground speed, m/s. Default: the envelope speed limit")
    yaw_deg: float | None = Field(default=None, description="Heading to hold, degrees. Default: unchanged")


class MissionItemModel(BaseModel):
    """One mission item. Fields a command does not use stay at zero."""

    # seq and other display fields sent back by the console are ignored.
    model_config = ConfigDict(extra="ignore", allow_inf_nan=False)

    command: MissionCommand
    lat: float = Field(default=0.0, description="Latitude, degrees")
    lon: float = Field(default=0.0, description="Longitude, degrees")
    alt_m: float = Field(default=0.0, description="Height above home, m")
    hold_s: float = Field(default=0.0, description="WAYPOINT: hold time at the point, s")
    radius_m: float = Field(default=0.0, description="LOITER_TURNS: circle radius, m")
    turns: float = Field(default=0.0, description="LOITER_TURNS: number of turns")
    time_s: float = Field(default=0.0, description="LOITER_TIME: loiter time, s")
    speed_ms: float = Field(default=0.0, description="DO_CHANGE_SPEED: ground speed, m/s")


class HomeModel(ApiModel):
    lat: float
    lon: float
    alt_m: float = 0.0


class MissionRequest(ApiModel):
    items: list[MissionItemModel] = Field(max_length=1000)


class MissionUploadRequest(MissionRequest):
    verify: bool = Field(default=True, description="Download the mission again and compare it item by item")


class MissionExportRequest(MissionRequest):
    home: HomeModel | None = Field(default=None, description="Home line of the file. Default: the vehicle home")


class MissionImportRequest(ApiModel):
    text: str = Field(max_length=400000, description="Content of a QGC WPL 110 .waypoints file")


class MissionCurrentRequest(ApiModel):
    seq: int = Field(ge=1, le=65535, description="Mission item to make current (1 is the first item)")


class SurveyRequest(ApiModel):
    """Survey grid: a polygon, or the default test box around home."""

    polygon: list[tuple[float, float]] | None = Field(
        default=None, max_length=64, description="Corners as [lat, lon] pairs, in order"
    )
    use_default_box: bool = Field(default=False, description="Use a square box centred on home")
    box_size_m: float = Field(default=40.0, gt=0.0, le=500.0, description="Side of the default box, m")
    alt_m: float = Field(default=10.0, description="Survey height above home, m")
    spacing_m: float = Field(default=8.0, gt=0.0, description="Distance between transects, m")
    angle_deg: float = Field(default=0.0, description="Compass direction of the transects, degrees")
    speed_ms: float | None = Field(default=None, description="Adds a DO_CHANGE_SPEED item when set")
    takeoff: bool = True
    rtl: bool = True


class ParamSetRequest(ApiModel):
    name: str = Field(min_length=1, max_length=16)
    # A JSON number only: true, false and numeric strings are refused.
    value: StrictFloat | StrictInt


class ParamValueRequest(ApiModel):
    value: StrictFloat | StrictInt


class TilePrefetchRequest(ApiModel):
    """Fill the offline tile cache for a bounding box."""

    south: float = Field(ge=-85.0511, le=85.0511)
    west: float = Field(ge=-180.0, le=180.0)
    north: float = Field(ge=-85.0511, le=85.0511)
    east: float = Field(ge=-180.0, le=180.0)
    z_min: int = Field(default=14, ge=0, le=22)
    z_max: int = Field(default=18, ge=0, le=22)
    # There is no upstream field: the console only downloads from the template
    # the operator configured at start (--tile-upstream or X500_TILE_UPSTREAM),
    # so a client cannot make the companion fetch a URL of its choice. A
    # request that names one is refused (extra fields are forbidden).
    max_tiles: int = Field(default=4000, ge=1, le=20000)


class DemoLogRequest(ApiModel):
    duration_s: float = Field(default=180.0, ge=20.0, le=1800.0)
    seed: int = Field(default=1, ge=0, le=1000000)
