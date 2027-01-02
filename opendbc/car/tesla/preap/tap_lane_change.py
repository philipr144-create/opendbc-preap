"""One-shot Pre-AP tap requests and signal ownership. No steering tuning."""

import json
import hashlib
import math
import os
import time
import uuid
from collections import deque
from pathlib import Path
from opendbc.car.tesla.values import CruiseButtons

from opendbc.car.tesla.preap.parked_signal_test import crc8

TAP_MAX = (
  0.5  # A half-stalk gesture is classified on release, without a dwell afterwards.
)
SPEED_MIN = 20 * 0.44704
STALK_MAX_AGE = 0.15
LINK_MAX_AGE = 0.25
MANEUVER_MAX = 10.0
REQUEST_PATH = "/dev/shm/nap_tap_lane_change_request.json"
ACK_PATH = "/dev/shm/nap_tap_lane_change_ack.json"
NAV_SIGNAL_REQUEST_PATH = "/dev/shm/nap_navigation_signal_request.json"
NAV_SIGNAL_STATUS_PATH = "/dev/shm/nap_navigation_signal_status.json"


class Snapshot:
  def __init__(self, path):
    self.path = Path(path)

  def read(self, now):
    try:
      with self.path.open() as stream:
        raw = stream.read(4097)
      data = json.loads(raw) if len(raw) <= 4096 else None
      stamp = data["time"]
      if (
        type(stamp) not in (int, float)
        or not math.isfinite(stamp)
        or not 0 <= now - stamp <= LINK_MAX_AGE
      ):
        return None
      return data
    except (OSError, ValueError, TypeError, KeyError):
      return None

  def write(self, data, now):
    temp = self.path.with_name(self.path.name + ".tmp")
    try:
      temp.write_text(json.dumps(dict(data, time=now), allow_nan=False))
      os.replace(temp, self.path)
      return True
    except (OSError, ValueError, TypeError):
      return False


class PhysicalStalk:
  """Only physical bus-0 frames create gestures; Panda TX receipts use bus 128.

  Retain every edge in a CAN batch, not just CANParser's final signal value.
  A stale stream, startup with stalk held, or invalid frame cannot create a tap.
  """

  def __init__(self):
    self.raw = None
    self.time = -math.inf
    self.direction = None
    self.started = None
    self.manual_started = None
    self.gesture = 0
    self.events = deque(maxlen=128)
    self.sent = deque(maxlen=128)

  def remember_tx(self, frame, now):
    if frame[0] == 0x45:
      self.sent.append((now, bytes(frame[1])))

  def feed(self, packets):
    for nanos, frames in packets:
      now = nanos * 1e-9
      for address, data, bus in frames:
        if address != 0x45 or bus != 0:
          continue
        raw = bytes(data)
        # Also exclude an exact recently transmitted frame if a CAN bridge
        # reflects it onto RX bus 0. Never use TX to refresh physical freshness.
        if any(
          0 <= now - stamp <= STALK_MAX_AGE and raw == sent for stamp, sent in self.sent
        ):
          continue
        if len(raw) != 8 or crc8(raw[:7]) != raw[7] or raw[2] & 3 == 3:
          self.raw, self.direction, self.started = None, None, None
          self.manual_started = None
          self.events.append(("invalid", self.gesture, 0, now))
          continue
        direction = raw[2] & 3
        if not 0 <= now - self.time <= STALK_MAX_AGE:
          self.direction, self.started = None, None
          self.manual_started = None
          self.events.append(("invalid", self.gesture, 0, now))
        previous = self.direction
        self.raw, self.time, self.direction = raw, now, direction
        if previous is None:
          continue  # Must observe neutral before a new press can be armed.
        if direction != previous:
          if direction:
            self.gesture += 1
            self.started = now if previous == 0 and not raw[0] & 63 else None
            self.manual_started = self.started
            self.events.append(("press", self.gesture, direction, now))
          else:
            is_tap = self.started is not None and 0 < now - self.started <= TAP_MAX
            self.events.append(
              ("tap" if is_tap else "release", self.gesture, previous, now)
            )
            self.started = None
            self.manual_started = None
        if raw[0] & 63:
          # Cruise input suppresses a tap gesture, but must not erase a
          # separately qualified physical turn hold already in progress.
          self.started = None
          if raw[0] & 63 == CruiseButtons.CANCEL:
            self.manual_started = None

  def fresh(self, now):
    return self.raw is not None and 0 <= now - self.time <= STALK_MAX_AGE


def signal_frame(raw, direction):
  """Preserve all live switch bits except indicator, counter and CRC."""
  if len(raw) != 8 or crc8(raw[:7]) != raw[7] or direction not in (0, 1, 2):
    raise ValueError("Invalid signal frame")
  if raw[0] & 63 or raw[2] & 3:
    raise ValueError("Physical cruise/indicator input has priority")
  out = bytearray(raw)
  out[2] = (out[2] & 252) | direction
  out[6] = (out[6] & 15) | ((((out[6] >> 4) + 1) % 16) << 4)
  out[7] = crc8(out[:7])
  return (0x45, bytes(out), 0)


def merge_cruise_indicator_frame(msg, direction):
  """Overlay indicator bits onto a valid cruise-only bus-0 0x45 frame.

  StockCCSpoofer emits cruise-only 0x45 frames (raw[0]&63 != 0, raw[2]&3 == 0).
  Preserving cruise bits and counter while overlaying TurnIndLvr_Stat prevents
  stock CC cancel/engage pulses from cancelling synthetic blinker holds.
  Any existing indicator bit or non-cruise 0x45 sender still fails closed.
  """
  if len(msg) != 3 or direction not in (0, 1, 2):
    return None
  address, data, bus = msg
  if address != 0x45 or bus != 0:
    return None
  raw = bytes(data)
  if len(raw) != 8 or crc8(raw[:7]) != raw[7]:
    return None
  if not (raw[0] & 63) or (raw[2] & 3):
    return None
  out = bytearray(raw)
  out[2] = (out[2] & 252) | direction
  out[7] = crc8(out[:7])
  return (0x45, bytes(out), 0)


def _classify_stw_slot(existing):
  """Return (free_bus, cruise_idx) for existing outgoing 0x45 frames."""
  stw_indices = [i for i, msg in enumerate(existing) if msg[0] == 0x45]
  if not stw_indices:
    return True, None
  if len(stw_indices) == 1 and merge_cruise_indicator_frame(existing[stw_indices[0]], 0) is not None:
    return True, stw_indices[0]
  return False, None


class TapController:
  """Car-side owner. Model feedback can accept/finish only the current request."""

  def __init__(self, request_path=REQUEST_PATH, ack_path=ACK_PATH, session=None):
    self.request = Snapshot(request_path)
    self.ack = Snapshot(ack_path)
    self.session = session or uuid.uuid4().hex
    self.request_id = 0
    self.direction = 0
    self.phase = "idle"
    self.reason = "off"
    self.started = 0.0
    self.model = None
    self.eligible_press = None
    self.suppress = False
    self.held_sent = False
    self.cleanup = deque()
    self.cleanup_deadline = 0.0
    self.last_raw_time = -math.inf


  def cancel(self, reason, now, manual=False):
    if self.phase in ("pending", "active"):
      self.phase = "cancelled"
      self.reason = reason
      self.suppress = True
      if self.held_sent and not manual:
        # Release held input, issue one cancellation tap, release that tap.
        self.cleanup = deque((0, self.direction, 0))
        self.cleanup_deadline = now + LINK_MAX_AGE
      self.held_sent = False
    if manual:
      self.cleanup.clear()  # Never counteract a new physical stalk action.
    self.eligible_press = None

  def update(
    self, stalk, cs, *, enabled, lateral_active, overriding, existing=(), now=None
  ):
    now = time.monotonic() if now is None else now
    owned_at_start = self.phase in ("pending", "active") or bool(self.cleanup)
    feedback = self.ack.read(now)
    link = (
      feedback is not None
      and feedback.get("controller") == self.session
      and isinstance(feedback.get("model"), str)
      and bool(feedback["model"])
      and feedback.get("status")
      in (
        "idle",
        "waiting",
        "starting",
        "finishing",
        "complete",
        "cancelled",
        "blocked",
      )
    )
    if not hasattr(self, 'params'):
      from openpilot.common.params import Params
      self.params = Params()
    
    if self.params.get_bool("NapTapLaneChange") is False:
      enabled = False

    eligible = (
      enabled
      and lateral_active
      and not overriding
      and cs.canValid
      and stalk.fresh(now)
      and math.isfinite(cs.vEgo)
      and cs.vEgo > SPEED_MIN
      and not (cs.leftBlinker and cs.rightBlinker)
      and str(cs.gearShifter) in ("drive", "low", "sport", "eco")
      and link
    )
    if not eligible:
      self.cancel(
        "disabled, inactive, takeover, speed, CAN or model freshness gate", now
      )
    if self.phase in ("pending", "active"):
      if feedback["model"] != self.model or now - self.started >= MANEUVER_MAX:
        self.cancel("model restarted or request timed out", now)
      elif feedback.get("id") == self.request_id:
        status = feedback.get("status")
        if status in ("waiting", "starting", "finishing"):
          self.phase = "active"
        elif status in ("complete", "cancelled", "blocked"):
          self.cancel(status, now)
          if status == "complete":
            self.phase = "complete"
      elif self.phase == "active" or now - self.started > LINK_MAX_AGE:
        self.cancel("request acknowledgement lost", now)
    for event, gesture, direction, stamp in stalk.events:
      if event == "invalid":
        self.cancel("physical stalk stream interrupted", now, manual=True)
      elif event == "press":
        was_active = (
          owned_at_start or self.phase in ("pending", "active") or bool(self.cleanup)
        )
        if was_active:
          self.cancel("physical stalk cancellation", now, manual=True)
        else:
          self.suppress = False
          self.eligible_press = (
            gesture if eligible and now - stamp <= STALK_MAX_AGE else None
          )
      elif event == "tap":
        if (
          eligible
          and gesture == self.eligible_press
          and not self.cleanup
          and self.phase not in ("pending", "active")
          and now - stamp <= STALK_MAX_AGE
        ):
          self.request_id, self.direction = gesture, direction
          self.phase, self.reason = "pending", "fresh physical half-stalk tap"
          self.started, self.model = now, feedback["model"]
          self.suppress = True
        self.eligible_press = None
      elif event == "release":
        self.eligible_press = None
    stalk.events.clear()

    # A physical action always wins, including during post-maneuver cleanup.
    if (stalk.direction and self.phase in ("pending", "active")) or (
      stalk.raw is not None and stalk.raw[0] & 63
    ):
      self.cancel("physical stalk input", now, manual=True)
    if self.cleanup and now > self.cleanup_deadline:
      self.cleanup.clear()
    sends = []
    free_bus, cruise_idx = _classify_stw_slot(existing)
    if (
      cs.canValid
      and stalk.fresh(now)
      and stalk.direction == 0
      and not stalk.raw[0] & 63
      and free_bus
    ):
      out_dir = None
      is_hold = False
      if self.cleanup and (cruise_idx is not None or stalk.time != self.last_raw_time):
        out_dir = self.cleanup.popleft()
      elif self.phase == "active" and (cruise_idx is not None or stalk.time != self.last_raw_time):
        out_dir = self.direction
        is_hold = True
      if out_dir is not None:
        if cruise_idx is not None:
          merged = merge_cruise_indicator_frame(existing[cruise_idx], out_dir)
          if merged is not None:
            if isinstance(existing, list):
              existing[cruise_idx] = merged
            else:
              sends.append(merged)
            if is_hold:
              self.held_sent = True
        else:
          sends.append(signal_frame(stalk.raw, out_dir))
          if is_hold:
            self.held_sent = True
          self.last_raw_time = stalk.time
    if self.phase == "active" and not free_bus:
      self.cancel("higher-priority STW sender has priority", now)
    for msg in (*existing, *sends):
      stalk.remember_tx(msg, now)
    published = self.request.write(
      {
        "controller": self.session,
        "id": self.request_id,
        "direction": self.direction,
        "phase": self.phase,
        "enabled": bool(enabled),
        "suppress": self.suppress,
        # `suppress` is a replay/cooldown latch, not signal ownership.  Publish
        # the actual synthetic-output lifetime separately so modeld cannot
        # mistake an enabled, completed, or cancelled tap for an active owner.
        "signal_active": self.phase == "active" or bool(self.cleanup),
        "gesture": stalk.gesture,
        "physical_direction": stalk.direction,
        # No detent bit exists in STW_ACTN_RQ. Require a physical press held
        # beyond the tap window, observed from neutral, with fresh RX frames.
        "manual_turn_direction": (stalk.direction if stalk.fresh(now)
                                  and stalk.manual_started is not None
                                  and now - stalk.manual_started > TAP_MAX else 0),
        "reason": self.reason,
      },
      now,
    )
    if not published:
      self.cancel("request publication failed", now)
      return []
    return sends


class NavigationSignalController:
  """Announce an already-authorized navigation maneuver on STW_ACTN_RQ.

  This controller never creates a model desire.  It only consumes the separate
  modeld request, and physical stalk/cruise input always wins.
  """

  def __init__(self, request_path=NAV_SIGNAL_REQUEST_PATH, status_path=NAV_SIGNAL_STATUS_PATH):
    self.request = Snapshot(request_path)
    self.status = Snapshot(status_path)
    self.direction = 0
    self.request_key = None
    self.request_identity = None
    self.cancelled_maneuvers = set()
    self.held_sent = False
    self.cleanup = deque()
    self.cleanup_deadline = 0.0
    self.last_raw_time = -math.inf
    self.last_tx_time = -math.inf
    self._drop_since = None

  def _stop(self, now, manual=False):
    old_direction = self.direction
    if self.held_sent and old_direction and not manual:
      # Release the held stalk request, cancel Tesla's latched indicator, then
      # release the cancellation pulse. This is the same sequence tap uses.
      self.cleanup = deque((0, old_direction, 0))
      self.cleanup_deadline = now + LINK_MAX_AGE
    if manual:
      self.cleanup.clear()
    self.direction = 0
    self.request_key = None
    self.request_identity = None
    self.held_sent = False
    self.last_tx_time = -math.inf
    self._drop_since = None

  def update(self, stalk, cs, *, lateral_active, overriding, existing=(), now=None):
    now = time.monotonic() if now is None else now
    request = self.request.read(now)
    requested_direction = request.get("direction") if request is not None else 0
    request_key = request.get("request_key") if request is not None else None
    identity=tuple(request.get(k) for k in ('controller','route_id','maneuver_id')) if request else ()
    identity_valid=(len(identity)==3 and all(isinstance(v,str) and 0<len(v)<=96 for v in identity))
    if identity_valid:
      identity_valid=request_key==hashlib.sha256(('|'.join(identity)).encode()).hexdigest()[:32]
    stationary=(request is not None and request.get('stationary_wait_allowed') is True
                and math.isfinite(cs.vEgo) and 0<=cs.vEgo<=.3
                and str(cs.gearShifter) in ('drive','low','sport','eco'))
    maneuver = identity[1:] if identity_valid else None
    # Keep cancellation across cleanup, stale snapshots, and renewed leases.
    # A different controller token cannot revive the same route step.
    if overriding:
      if self.request_identity is not None:
        self.cancelled_maneuvers.add(self.request_identity[1:])
      if maneuver is not None and request.get('active') is True:
        self.cancelled_maneuvers.add(maneuver)
    requested = (
      request is not None
      and request.get("active") is True and type(request.get('version')) is int and request.get('version')==2
      and request.get('signal_owner')=='navigation' and request.get('cadence_mode')=='factory'
      and identity_valid and type(requested_direction) is int and requested_direction in (1, 2)
      and isinstance(request_key, str)
      and bool(request_key)
      and cs.canValid
      and (lateral_active or stationary) and not overriding
      and maneuver not in self.cancelled_maneuvers
    )

    physical_input = (
      stalk.fresh(now)
      and stalk.raw is not None
      and (stalk.direction not in (None, 0) or bool(stalk.raw[0] & 63))
    )
    if physical_input:
      self._stop(now, manual=True)
    elif not requested:
      if self.direction:
        # Hold synthetic latched 0x45 blinker across brief <=0.45 s snapshot gaps;
        # override, disengage, CAN loss, or cancelled maneuver STILL stop in 1 tick!
        safe_hold = (
          not overriding
          and cs.canValid
          and (lateral_active or stationary)
          and (maneuver not in self.cancelled_maneuvers)
        )
        if safe_hold:
          if self._drop_since is None:
            self._drop_since = now
          if not (0 <= now - self._drop_since <= 0.45):
            self._stop(now)
        else:
          self._stop(now)
    elif self.direction and (requested_direction != self.direction or request_key != self.request_key or identity != self.request_identity):
      self._stop(now)
    else:
      self._drop_since = None

    if requested and not physical_input and not self.cleanup and not self.direction:
      self.direction = requested_direction
      self.request_key = request_key
      self.request_identity = identity

    if self.cleanup and now > self.cleanup_deadline:
      self.cleanup.clear()

    sends = []
    sent_active = False
    free_bus, cruise_idx = _classify_stw_slot(existing)
    if not free_bus and self.direction:
      self._stop(now)
    if (
      cs.canValid
      and stalk.fresh(now)
      and stalk.direction == 0
      and stalk.raw is not None
      and not stalk.raw[0] & 63
      and free_bus
    ):
      out_dir = None
      is_hold = False
      if self.cleanup and (cruise_idx is not None or stalk.time != self.last_raw_time):
        out_dir = self.cleanup.popleft()
      elif self.direction and (cruise_idx is not None or stalk.time != self.last_raw_time):
        out_dir = self.direction
        is_hold = True
      if out_dir is not None:
        if cruise_idx is not None:
          merged = merge_cruise_indicator_frame(existing[cruise_idx], out_dir)
          if merged is not None:
            if isinstance(existing, list):
              existing[cruise_idx] = merged
            else:
              sends.append(merged)
            stalk.remember_tx(merged, now)
            if is_hold:
              self.held_sent = True
              sent_active = True
        else:
          frame = signal_frame(stalk.raw, out_dir)
          sends.append(frame)
          if is_hold:
            self.held_sent = True
            sent_active = True
          self.last_raw_time = stalk.time

    for msg in sends:
      stalk.remember_tx(msg, now)
    if sent_active:
      self.last_tx_time = now
    blocked = (
      'no fresh model request' if request is None else
      'maneuver cancelled by driver takeover' if maneuver in self.cancelled_maneuvers else
      'request inactive' if not requested else
      'physical stalk or cruise input' if physical_input else
      'CAN or stalk data unavailable' if not cs.canValid or not stalk.fresh(now) or stalk.raw is None else
      'stalk not neutral' if stalk.direction != 0 or stalk.raw[0] & 63 else
      'another stalk sender active' if not free_bus else
      'waiting for fresh stalk frame' if stalk.time == self.last_raw_time else
      ''
    )
    self.status.write(
      {
        "active": bool(self.direction),
        "sent": bool(sent_active),
        "sent_recent": bool(self.direction and now-self.last_tx_time < .5),
        "held_sent": self.held_sent,
        "block_reason": blocked,
        "direction": self.direction,
        "maneuver_id": self.request_identity[2] if self.request_identity else "",
        "route_id": self.request_identity[1] if self.request_identity else "",
        "controller": self.request_identity[0] if self.request_identity else "",
        "request_key": self.request_key or "", "cadence_mode": "factory",
        "cleanup": bool(self.cleanup),
        "physical_override": physical_input,
        "request_valid": request is not None,
      },
      now,
    )
    return sends
