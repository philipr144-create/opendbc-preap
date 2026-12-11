import fcntl
import json
import math
import os
import tempfile
import numpy as np

NAP_SETTINGS_PATH = '/data/nap_settings.json'

def get_nap_settings() -> dict:
  try:
    if os.path.exists(NAP_SETTINGS_PATH):
      with open(NAP_SETTINGS_PATH, 'r') as f:
        fcntl.flock(f.fileno(), fcntl.LOCK_SH)
        try:
          data = json.load(f)
          if isinstance(data, dict):
            return data
        finally:
          fcntl.flock(f.fileno(), fcntl.LOCK_UN)
  except Exception:
    pass
  return {}

def update_nap_settings(updates: dict) -> dict:
  settings = get_nap_settings()
  settings.update(updates)
  try:
    parent = os.path.dirname(NAP_SETTINGS_PATH) or '/data'
    with tempfile.NamedTemporaryFile('w', dir=parent, delete=False) as tf:
      fcntl.flock(tf.fileno(), fcntl.LOCK_EX)
      try:
        json.dump(settings, tf, indent=2)
        tf.flush()
        os.fsync(tf.fileno())
      finally:
        fcntl.flock(tf.fileno(), fcntl.LOCK_UN)
      temp_name = tf.name
    os.replace(temp_name, NAP_SETTINGS_PATH)
  except Exception:
    pass
  return settings

def read_lead_closing_assist() -> bool:
  s = get_nap_settings()
  if 'lead_closing_assist' not in s:
    update_nap_settings({'lead_closing_assist': True})
    return True
  return bool(s.get('lead_closing_assist', True))

def write_lead_closing_assist(enabled: bool):
  update_nap_settings({'lead_closing_assist': bool(enabled)})

def read_fast_lead_lift() -> bool:
  s = get_nap_settings()
  if 'fast_lead_lift' not in s:
    update_nap_settings({'fast_lead_lift': True})
    return True
  return bool(s.get('fast_lead_lift', True))

def write_fast_lead_lift(enabled: bool):
  update_nap_settings({'fast_lead_lift': bool(enabled)})


class LeadClosingAssist:
  """Anticipatory regenerative braking cap with dual-lead tracking, hysteresis, and continuity."""

  def __init__(self):
    self.active = False
    self.last_valid_time = 0.0
    self.held_cap = None

  def update(self, v_ego: float, lead1, lead2, now: float, enabled: bool = True) -> float | None:
    if not enabled or v_ego < 4.0:
      self.active = False
      self.held_cap = None
      return None

    candidates = []
    for lead in (lead1, lead2):
      if lead is not None and getattr(lead, 'status', False):
        d_rel = float(lead.dRel)
        v_rel = float(lead.vRel)
        if d_rel > 0.0:
          candidates.append((d_rel, v_rel))

    if candidates:
      best_d, best_v = min(candidates, key=lambda c: c[0] / max(0.1, -c[1]) if c[1] < 0 else 999.0)
      closing_speed = -best_v

      # Entry/Exit Hysteresis:
      # Enter when closing speed >= 1.8 m/s (~4.0 mph) and distance <= 75m
      # Exit when closing speed <= 1.0 m/s (~2.2 mph) or distance >= 85m
      if not self.active:
        if closing_speed >= 1.8 and 10.0 <= best_d <= 75.0:
          self.active = True
      else:
        if closing_speed <= 1.0 or best_d > 85.0 or best_d < 5.0:
          self.active = False

      if self.active:
        safe_margin = max(5.0, best_d - 15.0)
        a_kin = -(closing_speed ** 2) / (2.0 * safe_margin)
        a_prop = -closing_speed * 0.15
        raw_cap = min(a_kin, a_prop)

        # Smooth taper blend as closing speed approaches the 1.0 m/s exit boundary
        blend = float(np.clip((closing_speed - 1.0) / (1.8 - 1.0), 0.0, 1.0))
        a_cap = blend * float(np.clip(raw_cap, -2.0, -0.2))

        self.held_cap = a_cap
        self.last_valid_time = now
        return a_cap

    # Continuity: preserve cap with decay across momentary (<= 0.4s) radarless vision dropouts
    if self.active and self.held_cap is not None and (now - self.last_valid_time <= 0.4):
      decay = max(0.0, 1.0 - (now - self.last_valid_time) / 0.4)
      return self.held_cap * decay

    self.active = False
    self.held_cap = None
    return None
