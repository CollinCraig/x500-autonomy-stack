"""RC input decoding for the RadioMaster Pocket (ELRS) transmitter.

RC_CHANNELS gives eight PWM values. This module names them, finds the flight
mode switch position and reads the Motor Emergency Stop switch.

Channel roles come from the autopilot parameters when they are known:

* FLTMODE_CH names the flight mode channel,
* the channel whose RCn_OPTION is 31 is the Motor Emergency Stop switch.

Until the parameters have been read, the defaults in RcConfig apply
(channel 6 flight mode, channel 7 Motor Emergency Stop).
"""

from __future__ import annotations

from dataclasses import dataclass
from typing import Any, Mapping, Sequence

from .telemetry import COPTER_MODES

PWM_MIN = 1000
PWM_MAX = 2000
PWM_VALID_MIN = 800
PWM_VALID_MAX = 2200
RC_OPTION_MOTOR_ESTOP = 31
# ArduPilot switch threshold: an auxiliary function is "high" above 1800 us.
SWITCH_HIGH_PWM = 1800
# Upper PWM edge of flight mode positions 1 to 5. Position 6 is everything above.
MODE_SWITCH_EDGES = (1230, 1360, 1490, 1620, 1749)

STICK_LABELS = ("Roll", "Pitch", "Throttle", "Yaw")


@dataclass(frozen=True)
class RcConfig:
    mode_channel: int = 6
    kill_channel: int = 7
    channel_count: int = 8


def mode_switch_position(pwm: int) -> int:
    """Flight mode switch position 1 to 6 for a PWM value, 0 when there is no signal."""
    if pwm < PWM_VALID_MIN or pwm > PWM_VALID_MAX:
        return 0
    for position, edge in enumerate(MODE_SWITCH_EDGES, start=1):
        if pwm <= edge:
            return position
    return 6


def _int_param(params: Mapping[str, float] | None, name: str) -> int | None:
    if not params or name not in params:
        return None
    try:
        return int(round(float(params[name])))
    except (TypeError, ValueError, OverflowError):
        return None


def channel_roles(params: Mapping[str, float] | None, config: RcConfig | None = None) -> tuple[int, int, str]:
    """Flight mode channel, kill switch channel and where the mapping came from."""
    cfg = config or RcConfig()
    mode_channel = cfg.mode_channel
    kill_channel = cfg.kill_channel
    source = "default"
    from_param = _int_param(params, "FLTMODE_CH")
    if from_param is not None and 1 <= from_param <= 16:
        mode_channel = from_param
        source = "parameters"
    for channel in range(1, 17):
        if _int_param(params, "RC%d_OPTION" % channel) == RC_OPTION_MOTOR_ESTOP:
            kill_channel = channel
            source = "parameters"
            break
    else:
        # Channel zero means an explicit readback ruled out the fallback.
        if mode_channel == kill_channel or (params and "RC%d_OPTION" % kill_channel in params):
            kill_channel = 0
            source = "parameters"
    return mode_channel, kill_channel, source


def decode_rc(
    channels: Sequence[int],
    params: Mapping[str, float] | None = None,
    config: RcConfig | None = None,
    valid: bool = True,
) -> dict[str, Any]:
    """Describe the RC input: labelled channels, mode switch and kill switch state."""
    cfg = config or RcConfig()
    mode_channel, kill_channel, source = channel_roles(params, cfg)
    values = [int(v) for v in list(channels)[: cfg.channel_count]]
    values += [0] * (cfg.channel_count - len(values))

    labels: list[str] = []
    aux = 0
    for index in range(1, cfg.channel_count + 1):
        if index <= 4:
            labels.append(STICK_LABELS[index - 1])
        elif index == mode_channel:
            labels.append("Flight Mode")
        elif index == kill_channel:
            labels.append("Kill Switch")
        else:
            aux += 1
            labels.append("Aux%d" % aux)

    def pwm_of(channel: int) -> int:
        return values[channel - 1] if 1 <= channel <= len(values) else 0

    mode_pwm = pwm_of(mode_channel)
    position = mode_switch_position(mode_pwm) if valid else 0
    mode_number = _int_param(params, "FLTMODE%d" % position) if position else None
    mode_name = COPTER_MODES.get(mode_number, "MODE_%d" % mode_number) if mode_number is not None else None

    kill_pwm = pwm_of(kill_channel)
    kill_signal = valid and PWM_VALID_MIN <= kill_pwm <= PWM_VALID_MAX
    kill_active = bool(kill_signal and kill_pwm >= SWITCH_HIGH_PWM)

    return {
        "valid": bool(valid),
        "channels": [
            {
                "ch": index,
                "label": labels[index - 1],
                "pwm": values[index - 1],
                "pct": round(max(0.0, min(1.0, (values[index - 1] - PWM_MIN) / float(PWM_MAX - PWM_MIN))) * 100.0, 1),
                "role": "mode" if index == mode_channel else ("kill" if index == kill_channel else ("stick" if index <= 4 else "aux")),
            }
            for index in range(1, cfg.channel_count + 1)
        ],
        "mapping_source": source,
        "mode_switch": {
            "channel": mode_channel,
            "pwm": mode_pwm,
            "position": position,
            "positions": 6,
            "mode": mode_name,
        },
        "kill_switch": {
            "channel": kill_channel,
            "pwm": kill_pwm,
            "active": kill_active,
            "state": "KILL ACTIVE" if kill_active else ("SAFE" if kill_signal else "NO SIGNAL"),
        },
    }
