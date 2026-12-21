"""
NAP (NotAutopilot) Parameter Keys

Single source of truth for all NAP param key names used by
the UI settings panel and Tesla Pre-AP car code.

Storage: openpilot Params system (params_keys.h)
"""


class NAPParamKeys:
  # Longitudinal Control
  ADAPTIVE_ACCEL = "NAPAdaptiveAccel"
  PEDAL_ENABLED = "NAPPedalEnabled"
  BRAKE_THROTTLE_RESUME = "NAPBrakeThrottleResume"
  FOLLOW_DISTANCE = "NAPFollowDistance"
  
  # Pedal Hardware
  PEDAL_PROFILE = "NAPPedalProfile"
  PEDAL_CAN_BUS = "NAPPedalCanBus"
  PEDAL_CALIB_DONE = "NAPPedalCalibDone"
  PEDAL_CALIB_MIN = "NAPPedalCalibMin"
  PEDAL_CALIB_MAX = "NAPPedalCalibMax"
  PEDAL_CALIB_FACTOR = "NAPPedalCalibFactor"
  PEDAL_CALIB_ZERO = "NAPPedalCalibZero"

  # Radar
  RADAR_ENABLED = "NAPRadarEnabled"
  RADAR_BEHIND_NOSECONE = "NAPRadarBehindNosecone"
  RADAR_OFFSET = "NAPRadarOffset"

  # iBooster / Braking

  # Pre-AP Lateral & Steering Features
  TAP_LANE_CHANGE = "NapTapLaneChange"
  CITY_TURNS = "NAPCityTurns"
  LANE_CENTERING = "NAPLaneCentering"
  LANE_CLEARANCE_GUARD = "NAPLaneClearanceGuard"
  LANE_CENTERING_STRENGTH = "NAPLaneCenteringStrength"
  LOW_SPEED_STEERING_RATE = "NAPLowSpeedSteeringRate"
  NAVIGATION_MANEUVERS = "NAPNavigationManeuvers"
  MAP_DRIVING_ASSIST = "NAPMapDrivingAssist"
  HIGHWAY_EXIT_ASSIST = "NAPHighwayExitAssist"
  PREDICTIVE_GRADE = "NAPPredictiveGrade"
  ANTICIPATORY_SPEED_LIMITS = "NAPAnticipatorySpeedLimits"

  # Advanced / Developer
  FORCE_PRE_AP = "NAPForcePreAP"
  PARKED_SIGNAL_TEST = "NAPParkedSignalTest"


# Default values matching params_keys.h declarations
DEFAULTS = {
  NAPParamKeys.TAP_LANE_CHANGE: False,
  NAPParamKeys.ADAPTIVE_ACCEL: True,
  NAPParamKeys.PEDAL_ENABLED: False,
  NAPParamKeys.BRAKE_THROTTLE_RESUME: True,
  NAPParamKeys.FOLLOW_DISTANCE: 4,
  NAPParamKeys.PEDAL_PROFILE: 4,
  NAPParamKeys.PEDAL_CAN_BUS: 2,
  NAPParamKeys.PEDAL_CALIB_DONE: False,
  NAPParamKeys.PEDAL_CALIB_MIN: -3.0,
  NAPParamKeys.PEDAL_CALIB_MAX: 99.6,
  NAPParamKeys.PEDAL_CALIB_FACTOR: 1.0,
  NAPParamKeys.PEDAL_CALIB_ZERO: 0.0,
  NAPParamKeys.RADAR_ENABLED: False,
  NAPParamKeys.RADAR_BEHIND_NOSECONE: False,
  NAPParamKeys.RADAR_OFFSET: 0.0,
  NAPParamKeys.FORCE_PRE_AP: True,
  NAPParamKeys.CITY_TURNS: True,
  NAPParamKeys.LANE_CENTERING: True,
  NAPParamKeys.LANE_CLEARANCE_GUARD: False,
  NAPParamKeys.LANE_CENTERING_STRENGTH: 1,
  NAPParamKeys.LOW_SPEED_STEERING_RATE: True,
  NAPParamKeys.NAVIGATION_MANEUVERS: True,
  NAPParamKeys.MAP_DRIVING_ASSIST: False,
  NAPParamKeys.HIGHWAY_EXIT_ASSIST: True,
  NAPParamKeys.PREDICTIVE_GRADE: True,
  NAPParamKeys.ANTICIPATORY_SPEED_LIMITS: True,
  NAPParamKeys.PARKED_SIGNAL_TEST: False,
}
