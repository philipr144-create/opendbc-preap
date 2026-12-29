import os
import copy
import math
import time

from opendbc.can import CANParser
from opendbc.car import Bus, structs
from opendbc.car.common.conversions import Conversions as CV
from opendbc.car.tesla.values import DBC, CANBUS, GEAR_MAP, STEER_THRESHOLD
from opendbc.car.tesla.preap.nap_params import NAPParamKeys
from opendbc.car.tesla.preap.tap_lane_change import PhysicalStalk
from opendbc.car.tesla.preap.resume_status import ResumeStatus
from opendbc.car.tesla.preap.steering_override import hands_on_override, takeover_torque_threshold
from opendbc.car.tesla.preap.nap_conf import nap_conf, PEDAL_DI_PRESSED

try:
  from openpilot.common.params import Params as _NAPParams
  _nap_params = _NAPParams()
except ImportError:
  _nap_params = None

# Pre-AP door signal names from GTW_carState
_DOORS = ("DOOR_STATE_FL", "DOOR_STATE_FR", "DOOR_STATE_RL", "DOOR_STATE_RR", "DOOR_STATE_FrontTrunk", "BOOT_STATE")
_resume_toggle_last_read_ms = 0
_resume_toggle_enabled = False

# NAP_FACTORY_CRUISE_EXP_SELECTOR_V1
# Factory cruise end-button: OFF -> Brake+Throttle Resume off, STANDBY -> on.
# Writes the same persistent parameter used by the on-screen button.
import queue as _nap_exp_queue_module
import threading as _nap_exp_threading
from openpilot.common.params import Params as _NapExpParams

_nap_exp_queue = _nap_exp_queue_module.SimpleQueue()
_nap_exp_worker_started = False
_nap_exp_candidate = None
_nap_exp_candidate_since = 0.0
_nap_exp_stable = None


def _nap_exp_writer():
  params = _NapExpParams()
  while True:
    enabled = _nap_exp_queue.get()
    try:
      while True:
        enabled = _nap_exp_queue.get_nowait()
    except _nap_exp_queue_module.Empty:
      pass

    try:
      if params.get_bool("NAPBrakeThrottleResume") != enabled:
        params.put_bool("NAPBrakeThrottleResume", enabled)
        print("NAP cruise switch: NAPBrakeThrottleResume =", enabled)
    except Exception as exc:
      print("NAP cruise switch parameter error:", exc)


def _nap_cruise_exp_switch(state, parser):
  global _nap_exp_candidate, _nap_exp_candidate_since
  global _nap_exp_stable, _nap_exp_worker_started

  now = time.monotonic()

  # Only trust a valid chassis CAN parser and the two confirmed
  # factory cruise arm states. Other states invalidate the baseline.
  if not getattr(parser, "can_valid", False) or state not in ("OFF", "STANDBY"):
    _nap_exp_candidate = None
    _nap_exp_stable = None
    return

  if state != _nap_exp_candidate:
    _nap_exp_candidate = state
    _nap_exp_candidate_since = now
    return

  # Ignore brief transitions or CAN noise.
  if now - _nap_exp_candidate_since < 0.30:
    return

  # At startup, learn the switch position without changing the
  # driver's existing on-screen Experimental selection.
  if _nap_exp_stable is None:
    _nap_exp_stable = state
    return

  if state == _nap_exp_stable:
    return

  _nap_exp_stable = state

  if not _nap_exp_worker_started:
    worker = _nap_exp_threading.Thread(
      target=_nap_exp_writer,
      name="nap-cruise-exp-switch",
      daemon=True,
    )
    worker.start()
    _nap_exp_worker_started = True

  _nap_exp_queue.put(state == "STANDBY")




def _brake_throttle_resume_enabled(curr_time_ms):
  global _resume_toggle_last_read_ms, _resume_toggle_enabled
  if _nap_params is None:
    return False
  if curr_time_ms - _resume_toggle_last_read_ms >= 1000:
    _resume_toggle_last_read_ms = curr_time_ms
    _resume_toggle_enabled = _nap_params.get_bool(NAPParamKeys.BRAKE_THROTTLE_RESUME)
  return _resume_toggle_enabled


def _current_time_millis():
  return int(round(time.monotonic() * 1000))


def update_preap(cs, can_parsers):
  cp_ap_party = can_parsers[Bus.ap_party]
  cp_pt = can_parsers[Bus.pt]
  cp_chassis = can_parsers[Bus.chassis]
  cs.tap_stalk = cp_chassis.physical_stalk
  ret = structs.CarState()

  # Vehicle speed
  ret.vEgoRaw = cp_chassis.vl["ESP_B"]["ESP_vehicleSpeed"] * CV.KPH_TO_MS
  ret.vEgo, ret.aEgo = cs.update_speed_kf(ret.vEgoRaw)

  # Gas pedal — threshold avoids sticky overrides from DI_pedalPos noise
  ret.gasPressed = cp_pt.vl["DI_torque1"]["DI_pedalPos"] > PEDAL_DI_PRESSED

  # Brake pedal
  ret.brake = 0
  real_brake_pressed = cp_chassis.vl["BrakeMessage"]["driverBrakeStatus"] == 2
  ret.brakePressed = real_brake_pressed
  ret.brake = 1.0 if real_brake_pressed else 0.0

  # --- HUMAN STEERING OVERRIDE (HSO) V3 ---
  ENABLE_HSO = True 
  # ----------------------------------------

  # Blinkers
  ret.leftBlinker = cp_chassis.vl["GTW_carState"]["BC_indicatorLStatus"] == 1
  ret.rightBlinker = cp_chassis.vl["GTW_carState"]["BC_indicatorRStatus"] == 1

  # Steering wheel
  epas_status = cp_chassis.vl["EPAS_sysStatus"]
  cs.hands_on_level = epas_status["EPAS_handsOnLevel"]
  ret.steeringAngleDeg = -epas_status["EPAS_internalSAS"]
  ret.steeringRateDeg = -cp_chassis.vl["STW_ANGLHP_STAT"]["StW_AnglHP_Spd"]
  ret.steeringTorque = -epas_status["EPAS_torsionBarTorque"]
  
  if ENABLE_HSO:
    speed_mph = ret.vEgo * 2.236936
    blinker_on = bool(ret.leftBlinker) != bool(ret.rightBlinker)
    hso_torque_threshold = takeover_torque_threshold(ret.vEgo, city_turn=blinker_on)
    is_overriding = hands_on_override(cs.hands_on_level, ret.steeringTorque, hso_torque_threshold) and ret.vEgo > 0.3
    # Restore the legacy 50-count accumulation above the low-speed band.
    # The controller separately honors level 3 and direct signaled override.
    override_filter = 2 if speed_mph < 15.0 else 50
    if speed_mph < 15.0 and not is_overriding:
      cs.steering_pressed_cnt = min(cs.steering_pressed_cnt, override_filter)
    ret.steeringPressed = cs.update_steering_pressed(is_overriding, override_filter)
    if blinker_on:
      # Immediate signal-gated handover, including standstill; no count delay.
      ret.steeringPressed = hands_on_override(cs.hands_on_level, ret.steeringTorque, hso_torque_threshold)
      cs.steering_pressed_cnt = 0
  else:
    ret.steeringPressed = cs.update_steering_pressed(abs(ret.steeringTorque) > STEER_THRESHOLD, 5)

  eac_status = cs.can_defines["EPAS_sysStatus"]["EPAS_eacStatus"].get(int(epas_status["EPAS_eacStatus"]), None)
  ret.steerFaultPermanent = eac_status == "EAC_FAULT"
  
  eac_error_code = cs.can_defines["EPAS_sysStatus"]["EPAS_eacErrorCode"].get(int(epas_status["EPAS_eacErrorCode"]), None)
  # A real EPAS request rejection inhibits lateral through the normal fault path.
  # Driver effort alone stays a temporary controller handover, not a rack fault.
  # Error codes 6/7/8/9 = EPAS request validators rejected angle/rate/safety.
  # All indicate the EPAS stopped steering — driver must be notified immediately.
  cs.epas_eac_status = eac_status
  cs.epas_eac_error_code = eac_error_code
  epas_rejecting = eac_status == "EAC_INHIBITED" and eac_error_code in (
    "EAC_ERROR_HIGH_ANGLE_REQ", "EAC_ERROR_HIGH_ANGLE_RATE_REQ",
    "EAC_ERROR_HIGH_ANGLE_SAFETY", "EAC_ERROR_HIGH_ANGLE_RATE_SAFETY",
    "EAR_ERROR_MAX_STEER_DELTA", "EAC_ERROR_HIGH_MMOT_SAFETY",
    "EAC_ERROR_HIGH_TORSION_SAFETY", "EAC_ERROR_PINION_VEL_DIFF",
  )
  ret.steerFaultTemporary = epas_rejecting
  # Preserve longitudinal engagement; do not treat driver handover as cancel.
  ret.steeringDisengage = False
  cs.engagement.handle_steering_disengage(ret.steeringDisengage)

  # Cruise state
  cruise_state = cs.can_defines["DI_state"]["DI_cruiseState"].get(int(cp_chassis.vl["DI_state"]["DI_cruiseState"]), None)
  cs.di_cruise_state = cruise_state or "OFF"
  _nap_cruise_exp_switch(cruise_state, cp_chassis)
  speed_units = cs.can_defines["DI_state"]["DI_speedUnits"].get(int(cp_chassis.vl["DI_state"]["DI_speedUnits"]), None)

  ret.cruiseState.available = True

  if speed_units is not None:
    cs.speed_units = speed_units

  if cs.enableLongControl and nap_conf.use_pedal:
    ret.cruiseState.speed = cs.pedal_speed_kph * CV.KPH_TO_MS
  else:
    if speed_units == "KPH":
      ret.cruiseState.speed = max(cp_chassis.vl["DI_state"]["DI_digitalSpeed"] * CV.KPH_TO_MS, 1e-3)
    elif speed_units == "MPH":
      ret.cruiseState.speed = max(cp_chassis.vl["DI_state"]["DI_digitalSpeed"] * CV.MPH_TO_MS, 1e-3)

  ret.cruiseState.standstill = False
  ret.standstill = cruise_state == "STANDSTILL"
  ret.accFaulted = cruise_state == "FAULT"

  # Gear
  ret.gearShifter = GEAR_MAP[cs.can_defines["DI_torque2"]["DI_gear"].get(int(cp_chassis.vl["DI_torque2"]["DI_gear"]), "DI_GEAR_INVALID")]

  # Doors
  ret.doorOpen = any((cs.can_defines["GTW_carState"][door].get(int(cp_chassis.vl["GTW_carState"][door]), "OPEN") == "OPEN") for door in _DOORS)


  # Seatbelt — SDM1 (0x201) collides with Comma Pedal, hardcode for now
  ret.seatbeltUnlatched = False

  # AEB/LKAS — Pre-AP has no DAS ECU
  ret.stockAeb = False
  ret.stockLkas = False

  # Buttons + engagement FSM
  cs.prev_cruise_buttons = cs.cruise_buttons
  cs.cruise_buttons = int(cp_chassis.vl["STW_ACTN_RQ"]["SpdCtrlLvr_Stat"])
  cs.msg_stw_actn_req = copy.copy(cp_chassis.vl["STW_ACTN_RQ"])

  # Follow distance dial (ignore 0 default/mock and 255 SNA; only write on genuine change)
  if _nap_params is not None:
    dtr_dist = int(cp_chassis.vl["STW_ACTN_RQ"]["DTR_Dist_Rq"])
    if dtr_dist not in (0, 255):
      stalk_follow = min((dtr_dist // 33) + 1, 7)
      if cs.prev_stalk_follow is None:
        cs.prev_stalk_follow = stalk_follow
      elif stalk_follow != cs.prev_stalk_follow:
        _nap_params.put(NAPParamKeys.FOLLOW_DISTANCE, stalk_follow)
        cs.prev_stalk_follow = stalk_follow

  curr_time_ms = _current_time_millis()
  use_pedal = nap_conf.use_pedal
  pedal_factor = float(nap_conf.pedal_factor)
  pedal_transform_valid = math.isfinite(pedal_factor) and abs(pedal_factor) > 1e-6
  pedal_long_allowed = use_pedal and pedal_transform_valid
  long_control_allowed = (not use_pedal) or pedal_transform_valid

  # Read fresh pedal feedback before evaluating a new resume gesture.
  gas_sensor = cp_ap_party.vl.get("GAS_SENSOR", {})
  cs.pedal.update(gas_sensor, curr_time_ms)
  cs.pedal.update_torque(cp_pt.vl.get("DI_torque1", {}))
  cs.pedal_interceptor_value = cs.pedal.interceptor_value
  cs.pedal_timeout = cs.pedal.timeout
  if use_pedal:
    ret.gasPressed = cs.pedal.gas_pressed

  button_events = cs.engagement.process_buttons(
    cs.cruise_buttons, cs.prev_cruise_buttons, curr_time_ms,
    ret.vEgo, cs.speed_units, use_pedal, pedal_long_allowed,
    long_control_allowed, real_brake_pressed, cs.di_cruise_state)
  # Suppress brakePressed so generic brake-disengage path doesn't kill lateral
  ret.brakePressed = False
  ret.buttonEvents = button_events

  can_engage = cs.engagement.check_can_engage(ret.doorOpen, ret.gearShifter, ret.seatbeltUnlatched)
  cs.engagement.process_brake_resume(
    curr_time_ms, ret.vEgo, real_brake_pressed, ret.gasPressed,
    cs.pedal.available, pedal_long_allowed, can_engage,
    _brake_throttle_resume_enabled(curr_time_ms))
  if not hasattr(cs, "resume_status"):
    cs.resume_status = ResumeStatus()
  cs.resume_status.publish(cs.engagement, real_brake_pressed, cs.pedal.available,
                           can_engage, _brake_throttle_resume_enabled(curr_time_ms))
  ret.cruiseState.enabled = cs.engagement.cruiseEnabled and can_engage
  if cs.engagement.enableLongControl and use_pedal:
    ret.cruiseState.speed = cs.engagement.pedal_speed_kph * CV.KPH_TO_MS

  # Bridge engagement state for carcontroller
  cs.cruiseEnabled = cs.engagement.cruiseEnabled
  cs.enableLongControl = cs.engagement.enableLongControl
  cs.enableJustCC = cs.engagement.enableJustCC
  cs.pedal_speed_kph = cs.engagement.pedal_speed_kph
  cs.longCtrlEvent = cs.engagement.longCtrlEvent
  cs.preap_cc_cancel_needed = cs.engagement.preap_cc_cancel_needed
  cs.preap_cc_engage_needed = cs.engagement.preap_cc_engage_needed

  cs.das_control = None
  cs.cruise_enabled_prev = ret.cruiseState.enabled

  ret.pedalMaxRegen = cs.pccEvent == "pedalMaxRegen"
  ret.teslaCCEngaged = cs.pccEvent == "teslaCCEngaged"
  ret.teslaCCDisengaged = cs.pccEvent == "teslaCCDisengaged"
  ret.teslaCCNotArmed = (
    not nap_conf.use_pedal
    and cs.cruiseEnabled
    and cs.enableLongControl
    and cs.di_cruise_state not in ("STANDBY", "ENABLED")
  )
  ret.pedalLongActive = cs.enableLongControl and nap_conf.use_pedal


  # NAP Dashboard: Instant Speed Offset & Trim Override (cached 1s + mtime)
  try:
    import json as _json, time as _time
    _now = _time.monotonic()
    if _now - getattr(cs, '_nap_sett_t', -10.0) >= 1.0:
      cs._nap_sett_t = _now
      _st = os.stat('/data/nap_settings.json').st_mtime
      if _st != getattr(cs, '_nap_sett_mt', None):
        with open('/data/nap_settings.json') as stream:
          _sett = _json.load(stream)
        _off = 5.0 if _sett.get('speed_offset', False) else 0.0
        _trim = float(_sett.get('speed_trim', 0.0))
        if not math.isfinite(_trim) or not -5.0 <= _trim <= 5.0:
          _trim = 0.0
        cs._nap_sett_delta = (_off + _trim) * CV.MPH_TO_MS
        cs._nap_sett_mt = _st
    ret.cruiseState.speed += getattr(cs, '_nap_sett_delta', 0.0)
  except Exception:
    pass

  # Final pedal target boundary, after all map, resume, button and trim writers.
  if use_pedal:
    from opendbc.car.tesla.preap.engagement import PEDAL_MAX_TARGET_KPH
    speed = ret.cruiseState.speed
    ret.cruiseState.speed = min(PEDAL_MAX_TARGET_KPH * CV.KPH_TO_MS, max(0.0, speed)) if math.isfinite(speed) else 0.0

  return ret


class PreAPChassisParser(CANParser):
  def __init__(self, *args, **kwargs):
    super().__init__(*args, **kwargs)
    self.physical_stalk = PhysicalStalk()

  def update(self, packets, sendcan=False):
    self.physical_stalk.feed(packets)
    return super().update(packets, sendcan=sendcan)


def get_preap_can_parsers(CP):
  chassis_messages = [
    ("ESP_B", 0), ("BrakeMessage", 0), ("DI_state", 0), ("DI_torque2", 0),
    ("GTW_carState", 0), ("STW_ANGLHP_STAT", 0), ("EPAS_sysStatus", 0), ("STW_ACTN_RQ", 0),
  ]
  pt_messages = [("DI_torque1", 0), ("ESP_B", 0)]
  party_messages = [("ESP_B", 0)]

  pedal_bus = 0 if nap_conf.pedal_can_zero else 2
  # math.nan frequency = don't invalidate CAN health if pedal is absent
  pedal_messages = [("GAS_SENSOR", math.nan)]

  ap_messages = [("ESP_B", 0)]

  return {
    Bus.party: CANParser(DBC[CP.carFingerprint][Bus.party], party_messages, CANBUS.party),
    Bus.ap_party: CANParser(DBC[CP.carFingerprint][Bus.party], pedal_messages, pedal_bus),
    Bus.pt: CANParser(DBC[CP.carFingerprint][Bus.pt], pt_messages, CANBUS.party),
    Bus.ap_pt: CANParser(DBC[CP.carFingerprint][Bus.pt], [], CANBUS.party),
    Bus.chassis: PreAPChassisParser(DBC[CP.carFingerprint][Bus.chassis], chassis_messages, CANBUS.party),
  }
