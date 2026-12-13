"""Check pitch permission and feedforward before and after acceleration slew."""
import math
import time
import unittest
from types import SimpleNamespace as N
from unittest.mock import patch

from opendbc.car.tesla.preap.pitch_grade_assist import MAX_SUPPORT, OpenRoadPitchPermission, PitchGradeAssist
from opendbc.car.tesla.preap.virtual_das import VirtualDAS


def armed_assist():
  pitch = PitchGradeAssist(start_watcher=False)
  pitch._settings = ("on", True, .03)
  pitch.reset()
  for _ in range(600):
    pitch.update([0., .1, 0.], 25., .2, allowed=True)
  return pitch


class TestPitchBraking(unittest.TestCase):
  def test_brake_and_invalid_input_clear_on_first_tick(self):
    for request in (-.01, -1., math.nan, math.inf, -math.inf):
      pitch = armed_assist()
      self.assertEqual(pitch.applied_mps2, MAX_SUPPORT)
      self.assertEqual(pitch.update([0., .1, 0.], 25., request, allowed=True), 0.)
      self.assertLess(pitch.update([0., .1, 0.], 25., .05, allowed=True), .01)

  def test_positive_transient_preserves_smooth_decay(self):
    pitch = armed_assist()
    value = pitch.update([0., .1, 0.], 25., .8, allowed=True)
    self.assertGreater(value, 0.)
    self.assertLess(value, MAX_SUPPORT)

  def test_raw_braking_revokes_support_before_slew_crosses_zero(self):
    pitch = armed_assist()
    with patch("opendbc.car.tesla.preap.virtual_das.PitchGradeAssist", return_value=pitch):
      vdas = VirtualDAS(dt=.02)
    vdas.jerk_limiter.reset(.25)
    vdas.motor_jerk_limiter.reset(.35)
    vdas.update(-1., 25., 17., orientation_ned=[0., .1, 0.], allow_pitch=True)
    self.assertGreater(vdas.jerk_limiter.a_limited, 0.)
    self.assertEqual(vdas.grade_load, 0.)
    self.assertGreater(vdas.motor_accel, 0.)  # motor slew still enforced

  def test_fresh_negative_plan_vetoes_a_positive_actuator_request(self):
    class Feed(dict):
      def update(self, timeout):
        pass

      def all_checks(self, services):
        return True

    plan = N(aTarget=.1, hasLead=False, shouldStop=False, allowThrottle=True)
    feed = Feed(longitudinalPlan=plan, modelV2=N(action=N(shouldStop=False)))
    feed.recv_time = dict.fromkeys(feed, time.monotonic())
    gate = OpenRoadPitchPermission.__new__(OpenRoadPitchPermission)
    gate.sm, gate.pid_state = feed, 1
    cc = N(longActive=True, actuators=N(longControlState=1), hudControl=N(leadVisible=False), currentCurvature=0.)
    cs = N(out=N(gasPressed=False, brakePressed=False, leftBlinker=False, rightBlinker=False,
                 steeringAngleDeg=0., vCruise=90.))
    self.assertTrue(gate.allowed(cc, cs))
    for plan.aTarget in (-.01, math.nan, math.inf):
      self.assertFalse(gate.allowed(cc, cs))
    plan.aTarget = .1
    cs.out.vCruise = math.nan
    self.assertFalse(gate.allowed(cc, cs))
