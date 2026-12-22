"""4S battery profiles for the X500 V2: ArduPilot parameters and planning figures.

Two packs are in use on the airframe. They need different failsafe voltages,
and they give different mission endurance:

    battery_zeee_lipo      Zeee 4S LiPo
    battery_auline_liion   Auline 4S Li-ion

Each profile carries

* the ArduPilot parameter values the pack expects (the parameter inspector
  diffs the live vehicle against them, and params/battery_*.param are
  generated from them),
* planning figures for the mission planner: capacity, usable fraction, cruise
  speed and mean current.

Status of the numbers: the failsafe voltages match the companion safety
envelope (config.SafetyConfig). Capacity, current and speed are nominal
planning values. None of them has been measured on the airframe. Set the
capacity to the label of the pack that is actually flown.
"""

from __future__ import annotations

from dataclasses import dataclass, field, fields
from pathlib import Path
from typing import Any

from .config import SafetyConfig

PROFILE_LIPO = "battery_zeee_lipo"
PROFILE_LIION = "battery_auline_liion"
DEFAULT_PROFILE = PROFILE_LIPO


@dataclass(frozen=True)
class BatteryProfile:
    name: str
    label: str
    chemistry: str
    cells: int
    capacity_mah: float
    # Fraction of the capacity a mission plan may use before the low-voltage reserve.
    usable_fraction: float
    # Planning speed for transits, m/s. Li-ion cells sag more under load, so the
    # Li-ion plan flies slower legs.
    cruise_speed_ms: float
    # Mean pack current in hover and in cruise, A (nominal, not measured).
    hover_current_a: float
    cruise_current_a: float
    full_v: float
    low_v: float
    critical_v: float
    params: dict[str, float] = field(default_factory=dict)

    @property
    def usable_mah(self) -> float:
        return self.capacity_mah * self.usable_fraction

    def endurance_s(self, current_a: float | None = None) -> float:
        """Flight time on the usable capacity at a mean current."""
        amps = self.cruise_current_a if current_a is None else current_a
        if amps <= 0.0:
            return 0.0
        return self.usable_mah / 1000.0 / amps * 3600.0

    def safety_config(self) -> SafetyConfig:
        """Companion safety thresholds for this pack."""
        if self.chemistry == "liion":
            return SafetyConfig.liion_4s()
        return SafetyConfig()

    def cache_key(self) -> tuple[Any, ...]:
        """Every field as a hashable value, for caches of results that depend on the pack."""
        values = (getattr(self, item.name) for item in fields(self))
        return tuple(tuple(sorted(value.items())) if isinstance(value, dict) else value for value in values)

    def to_dict(self) -> dict[str, Any]:
        return {
            "name": self.name,
            "label": self.label,
            "chemistry": self.chemistry,
            "cells": self.cells,
            "capacity_mah": self.capacity_mah,
            "usable_fraction": self.usable_fraction,
            "cruise_speed_ms": self.cruise_speed_ms,
            "hover_current_a": self.hover_current_a,
            "cruise_current_a": self.cruise_current_a,
            "full_v": self.full_v,
            "low_v": self.low_v,
            "critical_v": self.critical_v,
            "endurance_s": round(self.endurance_s(), 1),
            "params": dict(self.params),
        }


def _profile_params(capacity_mah: float, low_v: float, critical_v: float, arm_v: float, volt_min: float) -> dict[str, float]:
    return {
        "BATT_CAPACITY": capacity_mah,
        "BATT_LOW_VOLT": low_v,
        "BATT_CRT_VOLT": critical_v,
        "BATT_ARM_VOLT": arm_v,
        # 2: RTL on low, 1: land on critical. Same actions as the companion envelope.
        "BATT_FS_LOW_ACT": 2.0,
        "BATT_FS_CRT_ACT": 1.0,
        "MOT_BAT_VOLT_MAX": 16.8,
        "MOT_BAT_VOLT_MIN": volt_min,
    }


ZEEE_LIPO = BatteryProfile(
    name=PROFILE_LIPO,
    label="Zeee 4S LiPo 5200 mAh",
    chemistry="lipo",
    cells=4,
    capacity_mah=5200.0,
    usable_fraction=0.80,
    cruise_speed_ms=3.0,
    hover_current_a=16.0,
    cruise_current_a=18.0,
    full_v=16.8,
    low_v=14.4,
    critical_v=14.0,
    # 3.6 V per cell low, 3.5 V per cell critical, 3.7 V per cell to arm.
    params=_profile_params(5200.0, 14.4, 14.0, 14.8, 13.2),
)

AULINE_LIION = BatteryProfile(
    name=PROFILE_LIION,
    label="Auline 4S Li-ion 8000 mAh",
    chemistry="liion",
    cells=4,
    capacity_mah=8000.0,
    usable_fraction=0.85,
    cruise_speed_ms=2.5,
    hover_current_a=17.5,
    cruise_current_a=19.0,
    full_v=16.8,
    low_v=13.2,
    critical_v=12.4,
    # 3.3 V per cell low, 3.1 V per cell critical, 3.5 V per cell to arm.
    params=_profile_params(8000.0, 13.2, 12.4, 14.0, 12.0),
)

PROFILES: dict[str, BatteryProfile] = {ZEEE_LIPO.name: ZEEE_LIPO, AULINE_LIION.name: AULINE_LIION}
# Short names accepted by the command line (--battery lipo, --battery liion).
ALIASES: dict[str, str] = {"lipo": PROFILE_LIPO, "liion": PROFILE_LIION}


def get_profile(name: str | None) -> BatteryProfile:
    """Look a profile up by full name or by its short alias."""
    if not name:
        return PROFILES[DEFAULT_PROFILE]
    key = ALIASES.get(name, name)
    if key not in PROFILES:
        raise KeyError("unknown battery profile: %s (known: %s)" % (name, ", ".join(sorted(PROFILES))))
    return PROFILES[key]


def profile_for_safety(safety: SafetyConfig) -> BatteryProfile:
    """The profile whose thresholds match a safety configuration."""
    for profile in PROFILES.values():
        if abs(profile.low_v - safety.batt_low_v) < 1e-6 and abs(profile.critical_v - safety.batt_critical_v) < 1e-6:
            return profile
    return PROFILES[DEFAULT_PROFILE]


# Parameter files ---------------------------------------------------------


def param_file_text(profile: BatteryProfile) -> str:
    """The Mission Planner parameter file for a profile (NAME,VALUE lines)."""
    lines = [
        "# %s.param" % profile.name,
        "# Battery overlay for the Holybro X500 V2: %s." % profile.label,
        "# Generated from src/x500_companion/battery_profiles.py by scripts/make_battery_params.py.",
        "# Load after params/x500_autonomy_ek3_src2.param. It replaces the battery lines of that file.",
        "# Start the companion with the matching --battery option so both layers use the same voltages.",
        "# BATT_CAPACITY is the nominal pack capacity. Set it to the label of the pack that is flown.",
        "# No end-of-line comments: Mission Planner drops lines that have text after the value.",
        "# None of these values has flown on the airframe yet.",
        "",
    ]
    for name, value in profile.params.items():
        lines.append("%s,%s" % (name, format_param_value(value)))
    return "\n".join(lines) + "\n"


def format_param_value(value: float) -> str:
    if float(value).is_integer():
        return str(int(value))
    return ("%.4f" % value).rstrip("0").rstrip(".")


def parse_param_file(text: str) -> dict[str, float]:
    """Parse NAME,VALUE or NAME VALUE lines. Comment and blank lines are skipped."""
    values: dict[str, float] = {}
    for raw in text.splitlines():
        line = raw.strip()
        if not line or line.startswith("#"):
            continue
        parts = line.replace(",", " ").split()
        if len(parts) < 2:
            continue
        try:
            values[parts[0]] = float(parts[1])
        except ValueError:
            continue
    return values


def default_params_dir() -> Path:
    """The params directory of a source checkout (next to src)."""
    return Path(__file__).resolve().parents[2] / "params"
