import math

from opendbc.car import structs
from opendbc.car.carlog import carlog
from opendbc.car.common.conversions import Conversions as CV
from opendbc.car.tesla.values import CruiseButtons

ButtonType = structs.CarState.ButtonEvent.Type

# Echo filter windows: suppress auto-cancel echoes from spoofed stalk messages
CANCEL_ECHO_WINDOW_MS = 600
SPOOF_ECHO_WINDOW_MS = 300
# Brake + throttle resume: acknowledge a fresh press only at or below 20 mph
PEDAL_MAX_TARGET_KPH = 145.0  # Same ceiling as openpilot cruise planning.
MAP_MAX_LIMIT_MS = 85.0 * CV.MPH_TO_MS

RESUME_MAX_SPEED_MS = 20.0 * 0.44704  # 20 mph (approx 8.94 m/s)


class PreAPEngagement:
  """Pre-AP engagement FSM: double-pull detection, target speed, brake override, CC spoof flags."""

  def __init__(self, double_pull_enabled, double_pull_window_ms):
    self.enableDoublePull = double_pull_enabled
    self.double_pull_window_ms = double_pull_window_ms

    self.cruiseEnabled = False
    self.enableLongControl = False
    self.enableJustCC = False
    self.pending_enable = False

    self.stalk_pull_time_ms = 0
    self.prev_stalk_pull_time_ms = -1000

    self.pedal_speed_kph = 0.0
    self.last_mpp_limit_mps = 0.0
    self.mpp_driver_offset_kph = 0.0
    self.voice_cruise_hold = False  # NAP_VOICE_HOLD_V1
    self.longCtrlEvent = None

    self.preap_cc_cancel_needed = False
    self.preap_cc_engage_needed = False
    self.preap_last_cc_spoof_ms = 0
    self.pending_cancel_at_ms = 0

    self.preap_brake_pressed_prev = False
    self.last_stalk_non_cancel_ms = -10000
    self.prev_steering_disengage = False
    self.brake_paused_long = False
    self.resume_target_kph = 0.0
    self.resume_ready_for_press = False
    self.resume_press_ms = 0
    self.resume_prev_gas_pressed = False
    self.model_cruise = False
    self.auto_speed_limit = True
    self.low_speed_handoff = False
    self.handoff_paused = False
    self.resume_sequence = 0
    self.pending_gas_resume_ms = 0

  def set_model_cruise(self, enabled):
    if self.model_cruise != enabled:
      self.model_cruise = enabled

  def set_auto_speed_limit(self, enabled):
    enabled = bool(enabled)
    if self.auto_speed_limit != enabled:
      if enabled:
        # Reacquire current map data when turned back on, even if unchanged.
        self.last_mpp_limit_mps = 0.0
      self.auto_speed_limit = enabled

  def clear_brake_resume(self):
    self.handoff_paused = False
    self.brake_paused_long = False
    self.resume_ready_for_press = False
    self.resume_press_ms = 0
    self.pending_gas_resume_ms = 0

  def process_brake_resume(self, curr_time_ms, v_ego, real_brake_pressed,
                           gas_pressed, pedal_available, pedal_long_allowed,
                           can_engage, enabled):
      gas_rising = gas_pressed and not self.resume_prev_gas_pressed
      self.resume_prev_gas_pressed = gas_pressed

      if not (enabled and can_engage and self.cruiseEnabled and pedal_long_allowed):
        self.clear_brake_resume()
        return False

      if not self.brake_paused_long:
        self.resume_ready_for_press = False
        self.resume_press_ms = 0
        self.pending_gas_resume_ms = 0
        return False

      # A stop often starts above the threshold. Enter the stricter policy
      # as soon as the paused car slows down, including the release frame.
      if self.low_speed_handoff and 0.0 <= v_ego < 7.0 * CV.MPH_TO_MS:
        self.handoff_paused = True
      if self.handoff_paused:
        # Never treat overlapping pedals or a pre-release tap as permission.
        self.pending_gas_resume_ms = 0
        if (not self.low_speed_handoff or not pedal_available or not math.isfinite(v_ego)
            or not 0.0 <= v_ego < 7.0 * CV.MPH_TO_MS or self._bounded_target(self.resume_target_kph) <= 0.0):
          self.clear_brake_resume()
          return False
        if real_brake_pressed:
          self.resume_ready_for_press = False
          return False
        if not gas_pressed:
          self.resume_ready_for_press = True
          return False
        if not self.resume_ready_for_press or not gas_rising:
          return False
        self.handoff_paused = False

      # Track brake release edge and buffer gas presses during foot transition
      if real_brake_pressed:
        if gas_pressed:
          self.pending_gas_resume_ms = curr_time_ms
        self.resume_ready_for_press = False
        self.resume_press_ms = 0
        return False

      if not pedal_available or not math.isfinite(v_ego) or v_ego < -0.1:
        self.resume_ready_for_press = False
        self.resume_press_ms = 0
        self.pending_gas_resume_ms = 0
        return False

      # Acknowledge fresh gas tap, active gas after release, or buffered transition tap (< 350ms)
      gas_resume = gas_rising or (gas_pressed and curr_time_ms - self.last_stalk_non_cancel_ms > 200)
      if not gas_resume and self.pending_gas_resume_ms > 0:
        if curr_time_ms - self.pending_gas_resume_ms <= 350:
          gas_resume = True
      self.pending_gas_resume_ms = 0

      if gas_resume and not self.enableLongControl and v_ego <= RESUME_MAX_SPEED_MS:
        self.enableLongControl = True
        self.enableJustCC = False
        if self._bounded_target(self.resume_target_kph) > 0:
          speed_uom_kph = CV.MPH_TO_KPH
          actual_kph = int(v_ego * CV.MS_TO_KPH / speed_uom_kph + 0.5) * speed_uom_kph
          self.pedal_speed_kph = self._bounded_target(max(self.resume_target_kph, actual_kph) if v_ego >= 5.0 else self.resume_target_kph)
        else:
          self.pedal_speed_kph = int(v_ego * CV.MS_TO_KPH)
        self.longCtrlEvent = "pccEnabled"
        self.brake_paused_long = False
        self.resume_sequence += 1
        self.resume_ready_for_press = False
        self.resume_press_ms = 0
        return True

      return False

  def handle_steering_disengage(self, steering_disengage):
    """Reset engagement on steering disengage rising edge."""
    if steering_disengage and not self.prev_steering_disengage:
      was_long_active = self.enableLongControl
      self.cruiseEnabled = False
      self.enableLongControl = False
      self.enableJustCC = False
      self.pending_enable = False
      self.pedal_speed_kph = 0.0
      self.stalk_pull_time_ms = 0
      self.prev_stalk_pull_time_ms = -1000
      self.pending_cancel_at_ms = 0
      self.clear_brake_resume()
      if was_long_active:
        self.longCtrlEvent = "pccDisabled"
    self.prev_steering_disengage = steering_disengage

  def process_buttons(self, cruise_buttons, prev_cruise_buttons, curr_time_ms,
                      v_ego, speed_units, use_pedal, pedal_long_allowed,
                      long_control_allowed, real_brake_pressed, di_cruise_state="OFF"):
    button_events = []

    # Stalk-spoof intent flags are single-frame events. Clear at the top so
    # downstream consumers (StockCCSpoofer) see them only on the frame they
    # are produced.
    self.preap_cc_cancel_needed = False
    self.preap_cc_engage_needed = False

    # A new longitudinal engagement session releases any voice speed hold.
    if not self.enableLongControl:
      self.voice_cruise_hold = False

    # Brake-pause resume via stalk: single pull MAIN or flick UP/DOWN immediately unpauses longitudinal
    if self.brake_paused_long and self.cruiseEnabled and not real_brake_pressed:
      stalk_resume_gesture = (
        (cruise_buttons == CruiseButtons.MAIN and prev_cruise_buttons != CruiseButtons.MAIN)
        or (CruiseButtons.is_accel(cruise_buttons) and prev_cruise_buttons != cruise_buttons)
        or (CruiseButtons.is_decel(cruise_buttons) and prev_cruise_buttons != cruise_buttons)
      )
      if stalk_resume_gesture:
        carlog.debug("STALK resume from brake-pause (button=%s)", cruise_buttons)
        self.enableLongControl = long_control_allowed
        self.enableJustCC = not long_control_allowed
        self.clear_brake_resume()
        self.pending_enable = False
        if pedal_long_allowed:
          self.longCtrlEvent = "pccEnabled"
          if self._bounded_target(self.resume_target_kph) > 0:
            speed_uom_kph = CV.MPH_TO_KPH if speed_units == "MPH" else 1.0
            actual_kph = int(v_ego * CV.MS_TO_KPH / speed_uom_kph + 0.5) * speed_uom_kph
            self.pedal_speed_kph = self._bounded_target(max(self.resume_target_kph, actual_kph) if v_ego >= 5.0 else self.resume_target_kph)
          else:
            self.pedal_speed_kph = self._capture_target_speed(v_ego, speed_units)
        return button_events

    # MAIN button: rising edge only
    if cruise_buttons == CruiseButtons.MAIN and prev_cruise_buttons != CruiseButtons.MAIN:
      self.clear_brake_resume()
      carlog.debug("STALK MAIN | cruiseEnabled=%s enableLong=%s pending=%s pedal=%s doublePull=%s",
                   self.cruiseEnabled, self.enableLongControl, self.pending_enable,
                   use_pedal, self.enableDoublePull)
      if self.enableDoublePull:
        self._handle_double_pull(curr_time_ms, v_ego, speed_units,
                                 use_pedal, pedal_long_allowed, long_control_allowed,
                                 di_cruise_state)
      else:
        carlog.debug("STALK single-pull engage — full control")
        self.cruiseEnabled = True
        self.pending_enable = False
        self.enableLongControl = long_control_allowed
        self.enableJustCC = not long_control_allowed
        if pedal_long_allowed:
          self.pedal_speed_kph = self._capture_target_speed(v_ego, speed_units)
        else:
          self.pedal_speed_kph = 0.0
          if not use_pedal and di_cruise_state == "STANDBY":
            self.preap_cc_engage_needed = True
            self.preap_last_cc_spoof_ms = curr_time_ms

    if cruise_buttons != prev_cruise_buttons:
      be = self._make_button_event(cruise_buttons, prev_cruise_buttons, curr_time_ms,
                                   v_ego, speed_units, use_pedal)
      button_events.append(be)

    # Double-pull window expired
    if self.pending_enable:
      if curr_time_ms - self.stalk_pull_time_ms > self.double_pull_window_ms:
        self.pending_enable = False

    # Brake drops longitudinal while keeping lateral (pedal mode only)
    brake_rising_edge = real_brake_pressed and not self.preap_brake_pressed_prev
    if use_pedal:
      if (brake_rising_edge or (self.low_speed_handoff and real_brake_pressed and v_ego < 7.0 * CV.MPH_TO_MS)) and self.cruiseEnabled and self.enableLongControl:
        carlog.debug("BRAKE rising edge — dropping longitudinal")
        self.resume_target_kph = self.pedal_speed_kph
        self.voice_cruise_hold = False  # End voice hold when long pauses.
        self.brake_paused_long = True
        self.handoff_paused = self.low_speed_handoff and 0.0 <= v_ego < 7.0 * CV.MPH_TO_MS
        self.resume_ready_for_press = False
        self.resume_press_ms = 0
        self.enableLongControl = False
        self.enableJustCC = True
        self.pending_enable = False
        self.pedal_speed_kph = 0.0
        self.longCtrlEvent = "pccDisabled"
    self.preap_brake_pressed_prev = real_brake_pressed

    # MPP remains active, but cannot replace a voice-held manual target.
    # NAP_VOICE_HOLD_V1
    # Auto-update target speed when speed limit changes while driving
    if use_pedal and self.enableLongControl and not self.voice_cruise_hold and self.auto_speed_limit:
      if curr_time_ms - getattr(self, '_mpp_read_ms', -1000) >= 100:
        self._mpp_read_ms = curr_time_ms
        self._mpp_cached_limit = self._read_map_limit()
      limit_mps = getattr(self, '_mpp_cached_limit', None)
      if limit_mps is not None and limit_mps != self.last_mpp_limit_mps:
        # Only physical stalk changes create an offset. A capture/resume target
        # must never be compared with a map limit from an earlier session.
        self.last_mpp_limit_mps = limit_mps
        self.pedal_speed_kph = min(PEDAL_MAX_TARGET_KPH, round(
          round(limit_mps * CV.MS_TO_KPH, 1) + self.mpp_driver_offset_kph, 1))

    # Consume voice requests after MPP and physical-stalk processing.
    # A physical stalk input in the same frame wins over the request.
    if cruise_buttons == prev_cruise_buttons:
      if curr_time_ms - getattr(self, '_voice_req_ms', -1000) >= 100:
        self._voice_req_ms = curr_time_ms
        self._consume_voice_speed_request(use_pedal, real_brake_pressed)

    if use_pedal:
      self.pedal_speed_kph = self._bounded_target(self.pedal_speed_kph)
      self.resume_target_kph = self._bounded_target(self.resume_target_kph)
    return button_events

  @staticmethod
  def _bounded_target(value):
    return min(PEDAL_MAX_TARGET_KPH, max(0.0, value)) if math.isfinite(value) else 0.0

  @staticmethod
  def _read_map_limit():
    import os
    import time
    path = "/dev/shm/mpp_speed_limit"
    try:
      with open(path) as stream:
        age = time.time() - os.fstat(stream.fileno()).st_mtime
        raw = stream.read(65)
      value = float(raw)
      if len(raw) <= 64 and 0 <= age <= 2.0 and math.isfinite(value) and 0 < value <= MAP_MAX_LIMIT_MS:
        return value
    except (OSError, ValueError, OverflowError):
      pass
    return None

  def _remember_driver_offset(self):
    if self.last_mpp_limit_mps > 0:
      self.mpp_driver_offset_kph = max(0.0, self.pedal_speed_kph - round(self.last_mpp_limit_mps * CV.MS_TO_KPH, 1))

  def _consume_voice_speed_request(self, use_pedal, real_brake_pressed):
    # NAP_VOICE_HOLD_V1. A one-shot request, never a second speed writer.
    import json
    import os
    import time
    from pathlib import Path
    request_path = Path('/dev/shm/nap_voice_cruise_request.json')
    ack_path = Path('/dev/shm/nap_voice_cruise_ack.json')
    try:
      raw = request_path.read_text()
    except FileNotFoundError:
      return
    except OSError:
      return
    try:
      request_path.unlink(missing_ok=True)
      req = json.loads(raw)
      speed = req.get('mph')
      request_id = req.get('id')
      created_ns = req.get('created_monotonic_ns')
      valid = (isinstance(request_id, str) and len(request_id) == 32
               and type(speed) is int and 5 <= speed <= 85
               and type(created_ns) is int
               and 0 <= time.monotonic_ns() - created_ns <= 8_000_000_000)
      accepted = bool(valid and use_pedal and self.enableLongControl and self.cruiseEnabled
                      and not real_brake_pressed)
      if accepted:
        self.pedal_speed_kph = speed * CV.MPH_TO_KPH
        self.voice_cruise_hold = True
      ack = {'id': request_id, 'applied': accepted,
             'status': 'applied' if accepted else 'rejected',
             'requested_mph': speed if valid else None,
             'active_hold': bool(self.voice_cruise_hold),
             'actual_kph': round(self.pedal_speed_kph, 2) if accepted else None}
      temp = ack_path.with_suffix('.tmp')
      temp.write_text(json.dumps(ack))
      os.replace(temp, ack_path)
    except (ValueError, TypeError, OSError):
      return

  def check_can_engage(self, door_open, gear_shifter, seatbelt_unlatched):
    """Check engagement prerequisites. Resets state if blocked."""
    in_drive = gear_shifter == structs.CarState.GearShifter.drive
    can_engage = not door_open and in_drive and not seatbelt_unlatched
    if not can_engage and self.cruiseEnabled:
      self.clear_brake_resume()
      carlog.debug("ENGAGE BLOCKED: door=%s gear=%s seatbelt=%s", door_open, gear_shifter, seatbelt_unlatched)
      self.cruiseEnabled = False
      self.enableLongControl = False
      self.enableJustCC = False
      self.pending_enable = False
    return can_engage

  def _handle_double_pull(self, curr_time_ms, v_ego, speed_units,
                          use_pedal, pedal_long_allowed, long_control_allowed,
                          di_cruise_state="OFF"):
    self.prev_stalk_pull_time_ms = self.stalk_pull_time_ms
    self.stalk_pull_time_ms = curr_time_ms
    double_pull = (self.stalk_pull_time_ms - self.prev_stalk_pull_time_ms) < self.double_pull_window_ms

    if double_pull:
      self.pending_cancel_at_ms = 0
      carlog.debug("STALK double-pull (dt=%dms)", self.stalk_pull_time_ms - self.prev_stalk_pull_time_ms)
      self.cruiseEnabled = True
      self.pending_enable = False
      self.enableLongControl = long_control_allowed
      self.enableJustCC = not long_control_allowed
      if pedal_long_allowed:
        self.longCtrlEvent = "pccEnabled"
        self.pedal_speed_kph = self._capture_target_speed(v_ego, speed_units)
      else:
        self.pedal_speed_kph = 0.0
        # Always fire engage_needed on a no-pedal double-pull. The first pull
        # already fired an immediate cancel; even if di_cruise_state still
        # reads ENABLED at this frame (CAN lag — DI hasn't observed the cancel
        # yet), our cancel is in-flight and will land within ~100ms, dropping
        # DI to STANDBY. The spoofer's ENGAGING phase exits cleanly if DI is
        # observed ENABLED on any frame, so a no-op retry costs nothing.
        if not use_pedal:
          self.preap_cc_engage_needed = True
          self.preap_last_cc_spoof_ms = curr_time_ms
    else:
      carlog.debug("STALK first pull — lateral only (window=%dms)", self.double_pull_window_ms)
      was_long_active = self.enableLongControl
      self.cruiseEnabled = True
      self.enableLongControl = False
      self.enableJustCC = True
      self.pedal_speed_kph = 0.0
      self.pending_enable = True
      if was_long_active:
        self.longCtrlEvent = "pccDisabled"
      # No-pedal: the driver's physical MAIN pull engages stock CC at the DI
      # whenever it's armed (STANDBY → ENABLED on the same pull). Fire the
      # cancel immediately so unintended CC engagement is killed within ~100 ms
      # (CANCEL_DELAY_FRAMES + frame slot alignment in the spoofer). A
      # subsequent second pull within the window will set engage_needed and
      # the spoofer will re-engage via SET_ACCEL — visible briefly as a
      # cancel-then-engage flicker, which is the safety-favoring tradeoff.
      if not use_pedal:
        self.preap_cc_cancel_needed = True
        self.preap_last_cc_spoof_ms = curr_time_ms

  def _make_button_event(self, cruise_buttons, prev_cruise_buttons, curr_time_ms,
                         v_ego, speed_units, use_pedal):
    be = structs.CarState.ButtonEvent()
    be.pressed = cruise_buttons != CruiseButtons.IDLE
    state = cruise_buttons if be.pressed else prev_cruise_buttons

    if state == CruiseButtons.MAIN:
      be.type = ButtonType.setCruise
      if be.pressed:
        self.last_stalk_non_cancel_ms = curr_time_ms

    elif state == CruiseButtons.CANCEL:
      # Suppress auto-cancel echoes from our spoofed stalk messages
      is_echo = (
        (self.cruiseEnabled and (curr_time_ms - self.last_stalk_non_cancel_ms) < CANCEL_ECHO_WINDOW_MS)
        or ((curr_time_ms - self.preap_last_cc_spoof_ms) < SPOOF_ECHO_WINDOW_MS)
      )
      if not is_echo:
        carlog.debug("STALK CANCEL — disabling all control")
        self.clear_brake_resume()
        be.type = ButtonType.cancel
        was_long_active = self.enableLongControl
        self.cruiseEnabled = False
        self.enableLongControl = False
        self.enableJustCC = False
        self.pending_enable = False
        self.pedal_speed_kph = 0.0
        self.stalk_pull_time_ms = 0
        self.prev_stalk_pull_time_ms = -1000
        self.pending_cancel_at_ms = 0
        if was_long_active:
          self.longCtrlEvent = "pccDisabled"
      else:
        be.type = ButtonType.unknown

    elif CruiseButtons.is_accel(state):
      be.type = ButtonType.accelCruise
      if be.pressed:
        self.last_stalk_non_cancel_ms = curr_time_ms
        # No-pedal: the DI handles speed adjust natively from the driver's
        # direct stalk message — NAP stays out. Only mutate our target when
        # we own longitudinal (pedal mode, long active).
        if use_pedal and self.enableLongControl:
          speed_uom_kph = CV.MPH_TO_KPH if speed_units == "MPH" else 1.0
          actual_kph = int(v_ego * CV.MS_TO_KPH / speed_uom_kph + 0.5) * speed_uom_kph
          if state == CruiseButtons.RES_ACCEL:
            self.pedal_speed_kph = max(self.pedal_speed_kph, actual_kph) + speed_uom_kph
          else:
            self.pedal_speed_kph = max(self.pedal_speed_kph, actual_kph) + 5 * speed_uom_kph
          self.pedal_speed_kph = min(self.pedal_speed_kph, PEDAL_MAX_TARGET_KPH)
          self._remember_driver_offset()

    elif CruiseButtons.is_decel(state):
      be.type = ButtonType.decelCruise
      if be.pressed:
        self.last_stalk_non_cancel_ms = curr_time_ms
        if use_pedal and self.enableLongControl:
          speed_uom_kph = CV.MPH_TO_KPH if speed_units == "MPH" else 1.0
          if state == CruiseButtons.DECEL_SET:
            self.pedal_speed_kph -= speed_uom_kph
          else:
            self.pedal_speed_kph -= 5 * speed_uom_kph
          self.pedal_speed_kph = max(self.pedal_speed_kph, 0.0)
          self._remember_driver_offset()

    else:
      be.type = ButtonType.unknown

    return be

  def _capture_target_speed(self, v_ego, speed_units):
    self.mpp_driver_offset_kph = 0.0
    limit_mps = self._read_map_limit() if self.auto_speed_limit else None
    self.last_mpp_limit_mps = limit_mps or 0.0
    if limit_mps is not None:
      return self._bounded_target(round(limit_mps * CV.MS_TO_KPH, 1))
    speed_uom_kph = CV.MPH_TO_KPH if speed_units == "MPH" else 1.0
    current_speed_kph = int(v_ego * CV.MS_TO_KPH / speed_uom_kph + 0.5) * speed_uom_kph
    return self._bounded_target(current_speed_kph)
