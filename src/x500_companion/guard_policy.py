"""The mavguard-rs policy the console runs behind, so refusals are reported honestly.

When the console's MAVLink link goes through mavguard-rs (its companion port,
for example tcp:127.0.0.1:5770), the guard refuses part of what the console
can send:

- arming (``allow_arm = false``): COMMAND_ACK DENIED, reason ``arm_not_allowed``
- MAV_CMD_MISSION_START: always blocked, reason ``dangerous_command_blocked``
- flight modes outside ``allowed_modes`` (GUIDED and AUTO in the shipped
  configuration): DENIED, reason ``mode_not_allowed``
- commands that are not in ``allow``: DENIED, reason ``command_not_allowlisted``
- PARAM_SET (``allow_param_set = false``): dropped without an answer, reason
  ``param_set_disabled`` or ``param_not_allowlisted``
- mission writes (MISSION_COUNT, MISSION_ITEM_INT, MISSION_CLEAR_ALL,
  MISSION_SET_CURRENT): never forwarded, dropped without an answer, reason
  ``message_not_allowed``

With ``x500-console --mavguard-config PATH`` the console reads the same TOML
file mavguard-rs runs with and refuses these up front, with the guard's own
reason code, instead of sending something that can only be denied or time
out. Without it, the console still checks the COMMAND_ACK of every command it
sends (see Orchestrator.submit), so a denial is never reported as a success.
"""

from __future__ import annotations

from dataclasses import dataclass, field
from pathlib import Path
from typing import Any

from .telemetry import COPTER_MODES, MODE_NUMBERS

GUARD_NAME = "mavguard-rs"

# MAV_CMD names (as mavguard-rs spells them in [commands] allow) of the
# commands the console sends for operator actions.
ARM_COMMAND = "COMPONENT_ARM_DISARM"
TAKEOFF_COMMAND = "NAV_TAKEOFF"
SET_MODE_COMMAND = "DO_SET_MODE"

# Mission writes are on mavguard-rs's NEVER_PASSTHROUGH list: no configuration
# can forward them.
MISSION_WRITE_MESSAGES = ("MISSION_COUNT", "MISSION_ITEM_INT", "MISSION_CLEAR_ALL", "MISSION_SET_CURRENT")


class GuardPolicyError(ValueError):
    """The mavguard-rs configuration cannot be read."""


@dataclass(frozen=True)
class GuardPolicy:
    """The parts of a mavguard-rs [commands] table the console has to respect."""

    source: str = ""
    allow_arm: bool = False
    allow_param_set: bool = False
    param_allowlist: tuple[str, ...] = ()
    allowed_modes: tuple[int, ...] = (5, 6, 9, 17)
    allowed_commands: tuple[str, ...] = (
        ARM_COMMAND,
        TAKEOFF_COMMAND,
        "NAV_LAND",
        "NAV_RETURN_TO_LAUNCH",
        SET_MODE_COMMAND,
        "CONDITION_YAW",
        "REQUEST_MESSAGE",
        "SET_MESSAGE_INTERVAL",
    )
    guard: str = field(default=GUARD_NAME)

    # Refusals ------------------------------------------------------------

    def _refusal(self, code: str, message: str, **extra: Any) -> dict[str, Any]:
        out: dict[str, Any] = {"ok": False, "code": code, "message": message, "blocked_by": self.guard}
        out.update(extra)
        return out

    def refuse_arm(self) -> dict[str, Any] | None:
        if ARM_COMMAND not in self.allowed_commands:
            return self._refusal(
                "command_not_allowlisted",
                "ARM blocked by %s: COMPONENT_ARM_DISARM is not in its allow list. Arm with the RC switch." % self.guard,
            )
        if not self.allow_arm:
            return self._refusal(
                "arm_not_allowed",
                "ARM blocked by %s policy (allow_arm = false): the companion may not arm. "
                "Arm with the RC switch." % self.guard,
            )
        return None

    def refuse_mission_start(self) -> dict[str, Any]:
        return self._refusal(
            "dangerous_command_blocked",
            "START MISSION blocked by %s: MAV_CMD_MISSION_START is on its permanent block list. "
            "Start the mission with the AUTO switch on the transmitter." % self.guard,
        )

    def refuse_mode(self, name: str) -> dict[str, Any] | None:
        if SET_MODE_COMMAND not in self.allowed_commands:
            return self._refusal(
                "command_not_allowlisted",
                "%s blocked by %s: DO_SET_MODE is not in its allow list" % (name, self.guard),
            )
        number = MODE_NUMBERS.get(name.upper())
        if number is None or number not in self.allowed_modes:
            allowed = ", ".join(COPTER_MODES.get(mode, str(mode)) for mode in self.allowed_modes) or "none"
            return self._refusal(
                "mode_not_allowed",
                "%s blocked by %s policy: the companion may only request %s. "
                "Select %s on the transmitter." % (name.upper(), self.guard, allowed, name.upper()),
            )
        return None

    def refuse_takeoff(self) -> dict[str, Any] | None:
        if TAKEOFF_COMMAND not in self.allowed_commands:
            return self._refusal(
                "command_not_allowlisted",
                "TAKEOFF blocked by %s: NAV_TAKEOFF is not in its allow list" % self.guard,
            )
        return None

    def refuse_mission_write(self, what: str) -> dict[str, Any]:
        return self._refusal(
            "message_not_allowed",
            "%s blocked by %s: mission writes (%s) are never forwarded to the autopilot. "
            "Write the mission from a ground station on the telemetry radio." % (what, self.guard, ", ".join(MISSION_WRITE_MESSAGES)),
        )

    def refuse_param_write(self, name: str) -> dict[str, Any] | None:
        if not self.allow_param_set:
            return self._refusal(
                "param_set_disabled",
                "parameter write %s blocked by %s policy (allow_param_set = false). "
                "Change parameters from a ground station on the telemetry radio." % (name, self.guard),
            )
        if self.param_allowlist and name not in self.param_allowlist:
            return self._refusal(
                "param_not_allowlisted",
                "parameter write %s blocked by %s policy: %s is not in param_allowlist" % (name, self.guard, name),
            )
        return None

    def to_dict(self) -> dict[str, Any]:
        return {
            "guard": self.guard,
            "allow_arm": self.allow_arm,
            "allow_param_set": self.allow_param_set,
            "param_allowlist": list(self.param_allowlist),
            "allowed_modes": [COPTER_MODES.get(mode, str(mode)) for mode in self.allowed_modes],
            "mission_start": False,
            "mission_write": False,
        }


def _load_toml(text: str) -> dict[str, Any]:
    try:
        import tomllib  # Python 3.11+
    except ModuleNotFoundError:  # pragma: no cover - Python 3.10
        try:
            import tomli as tomllib  # type: ignore[no-redef]
        except ModuleNotFoundError as exc:
            raise GuardPolicyError("reading a mavguard-rs configuration needs Python 3.11 or the tomli package") from exc
    try:
        return tomllib.loads(text)
    except tomllib.TOMLDecodeError as exc:
        raise GuardPolicyError("not valid TOML: %s" % exc) from exc


def policy_from_toml(text: str, source: str = "") -> GuardPolicy:
    """Read the [commands] table of a mavguard-rs configuration."""
    data = _load_toml(text)
    commands = data.get("commands")
    if not isinstance(commands, dict):
        raise GuardPolicyError("no [commands] table: this is not a mavguard-rs configuration")
    defaults = GuardPolicy()

    def flag(key: str) -> bool:
        value = commands.get(key, False)
        if not isinstance(value, bool):
            raise GuardPolicyError("[commands] %s must be true or false" % key)
        return value

    def names(key: str, default: tuple[str, ...]) -> tuple[str, ...]:
        value = commands.get(key, list(default))
        if not isinstance(value, list) or not all(isinstance(item, str) for item in value):
            raise GuardPolicyError("[commands] %s must be a list of names" % key)
        return tuple(item.strip().upper() for item in value)

    modes = commands.get("allowed_modes", list(defaults.allowed_modes))
    if not isinstance(modes, list) or not all(isinstance(m, int) and not isinstance(m, bool) for m in modes):
        raise GuardPolicyError("[commands] allowed_modes must be a list of ArduCopter mode numbers")
    return GuardPolicy(
        source=source,
        allow_arm=flag("allow_arm"),
        allow_param_set=flag("allow_param_set"),
        param_allowlist=names("param_allowlist", ()),
        allowed_modes=tuple(int(m) for m in modes),
        allowed_commands=names("allow", defaults.allowed_commands),
    )


def load_policy(path: str | Path) -> GuardPolicy:
    """Read a mavguard-rs configuration file, such as config/x500_v2.toml."""
    file = Path(path)
    try:
        text = file.read_text(encoding="utf-8")
    except OSError as exc:
        raise GuardPolicyError("cannot read %s: %s" % (file, exc.strerror or exc)) from exc
    return policy_from_toml(text, str(file))
