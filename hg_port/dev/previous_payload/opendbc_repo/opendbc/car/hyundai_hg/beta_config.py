"""Development starting configuration, not a measured HG vehicle tune.

Live selection requires the installed beta's explicit selection record.
Installation starts in read-only mode; selection never bypasses engagement gates.
"""
BETA_CAR = "HYUNDAI_AZERA_HG_LATERAL_BETA"
STEER_MAX = 384
STEER_DELTA_UP = 4
STEER_DELTA_DOWN = 6
# Experimental EMS11 speed-floor profile. Real wheel speeds remain unmodified.
SAFETY_PARAM = 384 | 0x1000
MDPS_EMS_SPEED_FLOOR_KPH = 60
MIN_ACTIVE_SPEED_KPH = 0.0
MIN_ENGAGE_SPEED_KPH = 0.0
MAX_DEVELOPMENT_SPEED_KPH = 90.0
MASS_KG = 1700.0
WHEELBASE_M = 2.845
STEER_RATIO = 14.5
CENTER_TO_FRONT_RATIO = 0.4
TIRE_STIFFNESS_FACTOR = 1.0
STEER_ACTUATOR_DELAY_S = 0.1
PID_SPEED_BP_MS = [55.0 / 3.6, 90.0 / 3.6]
PID_KP = [0.05, 0.04]
PID_KI = [0.005, 0.004]
PID_KF = 0.00002
TORQUE_SIGN = 1
PHYSICAL_CALIBRATION_VALIDATED = False
