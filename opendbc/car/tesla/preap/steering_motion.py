"""Bounded critically-damped steering motion profiler with zero-lag rate feedforward.

No CAN or I/O. The supplied production limiter owns all physical limits.
Eliminates 20 Hz steering reversals and high-acceleration torque shocks while
tracking smooth turn-in and unwind ramps without steady-state filter lag.
"""
import math


def clip(x, low, high):
  return min(high, max(low, x))


class SteeringMotion:
  def __init__(self, dt=.02, acceleration=2000., error_budget=6.0, wn=16.0, zeta=1.0, vref_tau=0.04):
    if (not all(math.isfinite(x) for x in (dt, acceleration, error_budget, wn, zeta, vref_tau))
        or dt <= 0 or acceleration <= 0 or error_budget < 0 or wn <= 0 or zeta <= 0 or vref_tau < 0):
      raise ValueError('invalid motion settings')
    self.dt = dt
    self.acceleration = acceleration
    self.error_budget = error_budget
    self.wn = wn
    self.zeta = zeta
    self.vref_tau = vref_tau
    self.reset()

  def reset(self):
    self.reference = None
    self.previous_delta = 0.
    self.v_ref_filtered = 0.

  def seed(self, angle, rate_deg_s=0.):
    """Seed internal state after takeover recovery without a 1-tick rate reset."""
    if math.isfinite(angle) and math.isfinite(rate_deg_s):
      self.reference = float(angle)
      self.previous_delta = float(rate_deg_s) * self.dt
      self.v_ref_filtered = float(rate_deg_s)

  def update(self, target, previous, speed, measured, active, limits, vm, limiter, enabled=True):
    if not enabled or not active:
      self.reset()
      return limiter(target, previous, speed, measured, active, limits, vm)
    if not all(math.isfinite(x) for x in (target, previous, speed, measured)):
      self.reset()
      # A malformed input must not leave stale motion history. Production
      # health gating owns disengagement; keep this pure candidate finite.
      safe_meas = measured if math.isfinite(measured) else 0.
      safe_spd = speed if math.isfinite(speed) else 0.
      return limiter(safe_meas, safe_meas, safe_spd, safe_meas, False, limits, vm)

    if self.reference is None:
      self.reference = previous
    prev_ref = self.reference
    # A separate unsmoothed reference prevents small per-frame errors from
    # accumulating into a large hidden delay.
    self.reference = limiter(target, self.reference, speed, measured, active, limits, vm)

    v_ref_raw = (self.reference - prev_ref) / self.dt
    alpha = self.dt / (self.vref_tau + self.dt) if self.vref_tau > 0. else 1.0
    self.v_ref_filtered += alpha * (v_ref_raw - self.v_ref_filtered)

    v_prev = self.previous_delta / self.dt
    a_cmd = (self.wn * self.wn) * (self.reference - previous) + (2.0 * self.zeta * self.wn) * (self.v_ref_filtered - v_prev)
    a_cmd = clip(a_cmd, -self.acceleration, self.acceleration)
    v_next = v_prev + a_cmd * self.dt
    proposal = previous + v_next * self.dt

    # Soft anti-windup leash only if tracking error exceeds error_budget, still
    # bounded by acceleration so large jumps cannot create torque shocks.
    if self.error_budget > 0. and abs(self.reference - proposal) > self.error_budget:
      clamped = clip(proposal, self.reference - self.error_budget, self.reference + self.error_budget)
      delta_change = self.acceleration * self.dt * self.dt
      leash_delta = clip(clamped - previous, self.previous_delta - delta_change, self.previous_delta + delta_change)
      proposal = previous + leash_delta

    applied = limiter(proposal, previous, speed, measured, active, limits, vm)
    self.previous_delta = applied - previous
    return applied
