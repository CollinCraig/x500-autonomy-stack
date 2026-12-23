"""Configuration dataclasses. Defaults match the X500 V2 bring-up values."""

from __future__ import annotations

from dataclasses import dataclass, field
from typing import TYPE_CHECKING

from .geometry import CameraIntrinsics

if TYPE_CHECKING:
    from .guard_policy import GuardPolicy

# MicoAir MTF-01P rated range window.
MTF01P_MIN_RANGE_M = 0.08
MTF01P_MAX_RANGE_M = 12.0


@dataclass(frozen=True)
class CameraConfig:
    """OV9281: 1280 x 800 mono global shutter behind a 110 degree M12 lens.

    The 110 degree figure is treated as the horizontal field of view of an
    ideal pinhole. A real lens of this width has visible barrel distortion, so
    the hardware path needs a calibration and an undistort step before these
    intrinsics are trusted for ground projection.
    """

    sensor_width: int = 1280
    sensor_height: int = 800
    hfov_deg: float = 110.0
    proc_width: int = 640
    proc_height: int = 400
    fps: float = 10.0
    jpeg_quality: int = 70

    def intrinsics(self) -> CameraIntrinsics:
        full = CameraIntrinsics.from_hfov(self.sensor_width, self.sensor_height, self.hfov_deg)
        return full.scaled(self.proc_width, self.proc_height)


@dataclass(frozen=True)
class SafetyConfig:
    alt_ceiling_m: float = 30.0
    alt_floor_m: float = 0.8
    geofence_radius_m: float = 50.0
    geofence_margin_m: float = 2.0
    # 4S LiPo: 3.6 V per cell low, 3.5 V per cell critical.
    batt_low_v: float = 14.4
    batt_critical_v: float = 14.0
    batt_low_debounce_s: float = 3.0
    batt_critical_debounce_s: float = 1.0
    batt_sag_warn_v: float = 1.5
    heartbeat_timeout_s: float = 2.0
    # A local position older than this is not trusted, whatever the heartbeat
    # says: POSITION_INVALID (HOLD, no setpoints, no new manoeuvre).
    position_timeout_s: float = 2.0
    # A rangefinder, optical flow or EKF status report older than this is not
    # used: a landing descent and the GPS-denied return hold. In flight the fixed
    # limits (telemetry.SENSOR_TIMEOUT_S, EKF_TIMEOUT_S) apply when shorter.
    sensor_timeout_s: float = 1.5
    max_horizontal_speed_ms: float = 3.0
    max_climb_ms: float = 1.5
    max_descent_ms: float = 1.0
    ceiling_breach_margin_m: float = 2.0

    @classmethod
    def liion_4s(cls) -> "SafetyConfig":
        """Starting thresholds for a 4S Li-ion pack (3.3 V and 3.1 V per cell)."""
        return cls(batt_low_v=13.2, batt_critical_v=12.4)


@dataclass(frozen=True)
class SLZConfig:
    pad_diameter_m: float = 2.0
    eval_alt_m: float = 6.0
    reeval_alt_m: float = 7.0
    max_eval_alt_m: float = 10.0
    abort_climb_m: float = 3.0
    descent_rate_ms: float = 0.5
    touchdown_handoff_alt_m: float = 1.2
    eval_time_s: float = 2.0
    eval_timeout_s: float = 10.0
    candidate_persistence: float = 0.6
    arrive_horizontal_m: float = 0.5
    arrive_vertical_m: float = 0.4
    arrive_speed_ms: float = 0.5
    transit_speed_ms: float = 2.0
    hazard_confirm_frames: int = 2
    hazard_margin_m: float = 0.3
    min_replan_offset_m: float = 2.0
    max_replan_offset_m: float = 15.0
    range_variance_limit_m2: float = 0.01
    use_vision_abort: bool = True
    use_flatness_abort: bool = True
    max_replans: int = 4
    touchdown_timeout_s: float = 30.0


@dataclass(frozen=True)
class GpsDeniedConfig:
    hold_alt_min_m: float = 3.0
    hold_alt_max_m: float = 5.0
    cruise_alt_m: float = 4.0
    return_speed_ms: float = 2.0
    src2_ack_timeout_s: float = 3.0
    flow_settle_s: float = 2.0
    # ArduCopter keeps reporting an absolute position for several seconds after
    # the source set changes. The return only starts once the EKF reports
    # relative (flow) aiding, or the supervisor gives up and holds.
    flow_verify_timeout_s: float = 20.0
    min_flow_quality: int = 20
    max_range_m: float = MTF01P_MAX_RANGE_M
    max_ekf_variance: float = 0.8
    degraded_hold_s: float = 3.0
    home_search_radius_m: float = 6.0
    lock_frames: int = 3
    lock_consistency_m: float = 0.6
    lock_timeout_s: float = 20.0
    center_tolerance_m: float = 0.25
    descent_rate_ms: float = 0.4
    lock_loss_pause_s: float = 2.0
    touchdown_handoff_alt_m: float = 1.0
    restore_min_sats: int = 6
    restore_fix_hold_s: float = 3.0
    touchdown_timeout_s: float = 30.0


@dataclass(frozen=True)
class OrbitConfig:
    radius_m: float = 4.0
    min_radius_m: float = 2.0
    speed_ms: float = 1.2
    min_clearance_m: float = 4.0
    max_alt_agl_m: float = 11.0
    # Fraction of the vertical half field of view used to place the target.
    # The rest is margin for attitude changes and radius error.
    view_fraction: float = 0.65
    capture_interval_deg: float = 45.0
    lead_time_s: float = 0.2
    arrive_tolerance_m: float = 0.3
    # Time the vehicle must sit on station before the orbit starts.
    settle_s: float = 1.0
    exit_speed_ms: float = 0.3
    transit_speed_ms: float = 2.0
    clockwise: bool = True


@dataclass(frozen=True)
class GotoConfig:
    """Tap-to-GoTo: a GUIDED fly-to at a latitude, longitude and height above home."""

    default_alt_m: float = 10.0
    arrive_horizontal_m: float = 1.0
    arrive_vertical_m: float = 0.6
    arrive_speed_ms: float = 0.5
    # The global target is repeated at this interval while the vehicle is in transit.
    resend_s: float = 1.0
    timeout_margin_s: float = 30.0
    timeout_factor: float = 3.0


@dataclass(frozen=True)
class StackConfig:
    camera: CameraConfig = field(default_factory=CameraConfig)
    safety: SafetyConfig = field(default_factory=SafetyConfig)
    slz: SLZConfig = field(default_factory=SLZConfig)
    gps_denied: GpsDeniedConfig = field(default_factory=GpsDeniedConfig)
    orbit: OrbitConfig = field(default_factory=OrbitConfig)
    goto: GotoConfig = field(default_factory=GotoConfig)
    loop_rate_hz: float = 20.0
    # Loop rate while a mission or parameter transfer is running, so request and
    # response pairs are not paced by the control period.
    transfer_rate_hz: float = 100.0
    # In SITL the companion-side world adds injected obstacles to the range
    # profile, because the autopilot's simulated rangefinder cannot see them.
    range_profile_overlay: bool = False
    # Simulation-only operator commands (takeoff, hazard injection, GPS kill).
    sim_commands: bool = False
    takeoff_alt_m: float = 6.0
    # The mavguard-rs policy the MAVLink link runs behind (x500-console
    # --mavguard-config). Commands the guard can only deny are refused up
    # front with its reason code. None: no guard is declared.
    guard: GuardPolicy | None = None
