"""Pre-AP takeover effort: UI-adjustable thresholds with legacy HSO safety bypass."""
import json
import math
import os
from pathlib import Path
import time
from opendbc.car.tesla.values import STEER_THRESHOLD

TAKEOVER_CONFIG_PATH = Path("/data/nap_steer_takeover.json")
DEFAULT_LOW_SPEED_NM = 5.0
DEFAULT_HIGH_SPEED_NM = 3.0
LOW_MIN_NM, LOW_MAX_NM = 2.0, 10.0
HIGH_MIN_NM, HIGH_MAX_NM = 2.0, 8.0

_cfg_cache = {"low_speed_nm": DEFAULT_LOW_SPEED_NM, "high_speed_nm": DEFAULT_HIGH_SPEED_NM}
_cfg_mtime = -1.0
_cfg_checked_mono = -1e9


def _clamp_nm(value, lo, hi, default):
  try:
    v = float(value)
  except (TypeError, ValueError):
    return default
  if not math.isfinite(v):
    return default
  return round(max(lo, min(hi, v)), 2)


def read_takeover_config(path=TAKEOVER_CONFIG_PATH):
  """Read and validate steering takeover torque thresholds (defaults: 5.0 / 3.0 Nm)."""
  cfg = {
    "version": 1,
    "low_speed_nm": DEFAULT_LOW_SPEED_NM,
    "high_speed_nm": DEFAULT_HIGH_SPEED_NM,
    "low_min_nm": LOW_MIN_NM,
    "low_max_nm": LOW_MAX_NM,
    "high_min_nm": HIGH_MIN_NM,
    "high_max_nm": HIGH_MAX_NM,
  }
  try:
    raw = Path(path).read_text(encoding="utf-8")
    if len(raw) > 2048:
      return cfg
    data = json.loads(raw)
    if isinstance(data, dict):
      cfg["low_speed_nm"] = _clamp_nm(data.get("low_speed_nm"), LOW_MIN_NM, LOW_MAX_NM, DEFAULT_LOW_SPEED_NM)
      cfg["high_speed_nm"] = _clamp_nm(data.get("high_speed_nm"), HIGH_MIN_NM, HIGH_MAX_NM, DEFAULT_HIGH_SPEED_NM)
  except (OSError, ValueError, TypeError):
    pass
  return cfg


def write_takeover_config(updates, path=TAKEOVER_CONFIG_PATH):
  """Atomically save steering takeover torque thresholds."""
  global _cfg_cache, _cfg_mtime, _cfg_checked_mono
  cur = read_takeover_config(path)
  if isinstance(updates, dict):
    if "low_speed_nm" in updates:
      cur["low_speed_nm"] = _clamp_nm(updates["low_speed_nm"], LOW_MIN_NM, LOW_MAX_NM, cur["low_speed_nm"])
    if "high_speed_nm" in updates:
      cur["high_speed_nm"] = _clamp_nm(updates["high_speed_nm"], HIGH_MIN_NM, HIGH_MAX_NM, cur["high_speed_nm"])
  payload = {
    "version": 1,
    "low_speed_nm": cur["low_speed_nm"],
    "high_speed_nm": cur["high_speed_nm"],
    "updated_at": round(time.time(), 3),
  }
  target = Path(path)
  target.parent.mkdir(parents=True, exist_ok=True)
  tmp = target.with_name(f".{target.name}.{os.getpid()}.tmp")
  try:
    tmp.write_text(json.dumps(payload, indent=2, allow_nan=False), encoding="utf-8")
    os.replace(tmp, target)
  finally:
    try:
      tmp.unlink(missing_ok=True)
    except OSError:
      pass
  if target == TAKEOVER_CONFIG_PATH:
    _cfg_cache = {"low_speed_nm": cur["low_speed_nm"], "high_speed_nm": cur["high_speed_nm"]}
    try:
      _cfg_mtime = target.stat().st_mtime
    except OSError:
      _cfg_mtime = -1.0
    _cfg_checked_mono = time.monotonic()
  return read_takeover_config(path)


def _cached_takeover_thresholds():
  global _cfg_cache, _cfg_mtime, _cfg_checked_mono
  now = time.monotonic()
  if (now - _cfg_checked_mono) < 1.0:
    return _cfg_cache
  _cfg_checked_mono = now
  try:
    mt = TAKEOVER_CONFIG_PATH.stat().st_mtime
  except OSError:
    _cfg_mtime = -1.0
    _cfg_cache = {"low_speed_nm": DEFAULT_LOW_SPEED_NM, "high_speed_nm": DEFAULT_HIGH_SPEED_NM}
    return _cfg_cache
  if mt != _cfg_mtime:
    _cfg_mtime = mt
    c = read_takeover_config(TAKEOVER_CONFIG_PATH)
    _cfg_cache = {"low_speed_nm": c["low_speed_nm"], "high_speed_nm": c["high_speed_nm"]}
  return _cfg_cache


def takeover_torque_threshold(speed_mps, city_turn=False):
  speed_mph = speed_mps * 2.236936
  if not math.isfinite(speed_mph):
    return STEER_THRESHOLD
  # Read cached UI-adjustable thresholds (defaults: 5.0 Nm <15 mph, 3.0 Nm >=15 mph).
  # A blinker alone must not lower the threshold into rack/road torque.
  cfg = _cached_takeover_thresholds()
  if 0.0 <= speed_mph < 15.0:
    return cfg["low_speed_nm"]
  return cfg["high_speed_nm"]


def hands_on_override(level, torque, threshold=STEER_THRESHOLD):
  if not math.isfinite(torque) or not math.isfinite(threshold):
    return True
  # Restore the older level-3 bypass. Lighter contact does not bypass torque.
  return level >= 3 or abs(torque) > threshold
