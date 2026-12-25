"""Parameter table of the bench vehicle.

A small, realistic subset of an ArduCopter parameter set, so the parameter
inspector, the profile diff and the guarded editor can be exercised without an
autopilot. The values follow params/x500_autonomy_ek3_src2.param with the
Zeee LiPo battery profile, plus the handful of general parameters the console
reads (flight mode switch, RC options, navigation speeds).

Two values differ from the profile on purpose, so the diff view has something
to show on the bench: FENCE_MARGIN and GUID_TIMEOUT.
"""

from __future__ import annotations

BENCH_PARAMS: dict[str, float] = {
    # Simulator switches.
    "SIM_GPS1_ENABLE": 1.0,
    # Frame and arming.
    "FRAME_CLASS": 1.0,
    "FRAME_TYPE": 1.0,
    "ARMING_CHECK": 1.0,
    "DISARM_DELAY": 10.0,
    # Companion link and MTF-01P.
    "SERIAL2_PROTOCOL": 2.0,
    "SERIAL2_BAUD": 921.0,
    "SERIAL2_OPTIONS": 0.0,
    "BRD_SER2_RTSCTS": 0.0,
    "MAV3_EXT_STAT": 2.0,
    "MAV3_EXTRA3": 2.0,
    "SERIAL4_PROTOCOL": 1.0,
    "SERIAL4_BAUD": 115.0,
    "SERIAL4_OPTIONS": 0.0,
    "MAV4_OPTIONS": 2.0,
    "GPS2_TYPE": 0.0,
    "RNGFND1_TYPE": 10.0,
    "RNGFND1_ORIENT": 25.0,
    "RNGFND1_MIN": 0.08,
    "RNGFND1_MAX": 12.0,
    "FLOW_TYPE": 5.0,
    "FLOW_ORIENT_YAW": 0.0,
    # EKF3 source sets.
    "EK3_ENABLE": 1.0,
    "EK3_SRC1_POSXY": 3.0,
    "EK3_SRC1_VELXY": 3.0,
    "EK3_SRC1_POSZ": 1.0,
    "EK3_SRC1_VELZ": 3.0,
    "EK3_SRC1_YAW": 1.0,
    "EK3_SRC2_POSXY": 0.0,
    "EK3_SRC2_VELXY": 5.0,
    "EK3_SRC2_POSZ": 1.0,
    "EK3_SRC2_VELZ": 0.0,
    "EK3_SRC2_YAW": 1.0,
    "EK3_SRC_OPTIONS": 0.0,
    "EK3_FLOW_USE": 1.0,
    "EK3_FLOW_DELAY": 10.0,
    "EK3_RNG_USE_HGT": -1.0,
    # Bench uses the paired SITL modes on CH6 and Motor Emergency Stop on CH7.
    "FLTMODE_CH": 6.0,
    "FLTMODE1": 0.0,
    "FLTMODE2": 0.0,
    "FLTMODE3": 2.0,
    "FLTMODE4": 2.0,
    "FLTMODE5": 5.0,
    "FLTMODE6": 5.0,
    "RC6_OPTION": 0.0,
    "RC7_OPTION": 31.0,
    "RC8_OPTION": 90.0,
    "RC9_OPTION": 0.0,
    "RC10_OPTION": 55.0,
    # GUIDED behaviour. The profile expects GUID_TIMEOUT 3.
    "GUID_TIMEOUT": 5.0,
    "GUID_OPTIONS": 0.0,
    # Fence. The profile expects FENCE_MARGIN 2.
    "FENCE_ENABLE": 1.0,
    "FENCE_TYPE": 7.0,
    "FENCE_ACTION": 1.0,
    "FENCE_ALT_MAX": 30.0,
    "FENCE_RADIUS": 50.0,
    "FENCE_MARGIN": 3.0,
    # Battery: Zeee 4S LiPo profile.
    "BATT_MONITOR": 4.0,
    "BATT_CAPACITY": 5200.0,
    "BATT_LOW_VOLT": 14.4,
    "BATT_CRT_VOLT": 14.0,
    "BATT_ARM_VOLT": 14.8,
    "BATT_FS_LOW_ACT": 2.0,
    "BATT_FS_CRT_ACT": 1.0,
    "MOT_BAT_VOLT_MAX": 16.8,
    "MOT_BAT_VOLT_MIN": 13.2,
    "FS_EKF_ACTION": 1.0,
    "FS_EKF_THRESH": 0.8,
    # Navigation.
    "WPNAV_SPEED": 300.0,
    "WPNAV_SPEED_UP": 150.0,
    "WPNAV_SPEED_DN": 100.0,
    "WPNAV_RADIUS": 100.0,
    "WPNAV_ACCEL": 100.0,
    "RTL_ALT": 1500.0,
    "LAND_SPEED": 40.0,
    "ANGLE_MAX": 3000.0,
    "PILOT_SPEED_UP": 150.0,
    "LOIT_SPEED": 500.0,
    "CIRCLE_RADIUS": 1000.0,
}
