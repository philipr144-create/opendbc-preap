"""Experimental bounded steering motion shaping; offline candidate only.

No CAN or I/O. The supplied production limiter owns all physical limits.
The acceleration objective is soft: immediate tracking and safety can override it.
"""
import math


def clip(x, low, high):
  return min(high, max(low, x))


class SteeringMotion:
  def __init__(self, dt=.02, acceleration=3000., error_budget=.75):
    if not all(math.isfinite(x) for x in (dt, acceleration, error_budget)) or dt <= 0 or acceleration <= 0 or error_budget < 0:
      raise ValueError('invalid motion settings')
    self.dt, self.acceleration, self.error_budget = dt, acceleration, error_budget
    self.reset()

  def reset(self):
    self.reference = None
    self.previous_delta = 0.

  def update(self, target, previous, speed, measured, active, limits, vm, limiter, enabled=True):
    if not enabled or not active:
      self.reset()
      return limiter(target, previous, speed, measured, active, limits, vm)
    if not all(math.isfinite(x) for x in (target, previous, speed, measured)):
      self.reset()
      # A malformed input must not leave stale motion history. Production
      # health gating owns disengagement; keep this pure candidate finite.
      return limiter(measured if math.isfinite(measured) else 0.,
                     measured if math.isfinite(measured) else 0.,
                     speed if math.isfinite(speed) else 0.,
                     measured if math.isfinite(measured) else 0., False, limits, vm)
    if self.reference is None:
      self.reference = previous
    # A separate unsmoothed reference prevents small per-frame errors from
    # accumulating into a large hidden delay.
    self.reference = limiter(target, self.reference, speed, measured, active, limits, vm)
    desired_delta = target - previous
    delta_change = self.acceleration * self.dt**2
    delta = clip(desired_delta, self.previous_delta-delta_change, self.previous_delta+delta_change)
    proposal = clip(previous+delta, min(previous, target), max(previous, target))
    proposal = clip(proposal, self.reference-self.error_budget, self.reference+self.error_budget)
    proposal = clip(proposal, min(previous, target), max(previous, target))
    applied = limiter(proposal, previous, speed, measured, active, limits, vm)
    self.previous_delta = applied-previous
    return applied
