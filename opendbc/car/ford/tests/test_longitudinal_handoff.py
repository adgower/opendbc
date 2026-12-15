import unittest
from dataclasses import replace
from opendbc.car.ford.longitudinal_coordination import Feedback, PacedFeedback, PACING_VERSION, freeze_integral
from opendbc.car.ford.longitudinal_handoff import Handoff
from opendbc.car.ford.longitudinal_precharge import PRECHARGE_PROTOCOL_VERSION


class TestHandoff(unittest.TestCase):
  def settle(self, h, target=0.2):
    rows = []
    for i in range(1, 102):
      rows.append(h.update(i * 0.02, True, False, target, True, False))
    return rows

  def test_braking_withdraws_immediately(self):
    h = Handoff()
    self.settle(h)
    self.assertEqual(h.update(2.04, True, True, 0.3, True, False).gas, -5)

  def test_resume_is_bounded_without_sentinel_interpolation(self):
    h = Handoff()
    rows = self.settle(h, 1)
    valid = [r.gas for r in rows if r.gas != -5]
    self.assertEqual(valid[0], 0)
    self.assertTrue(all(b - a <= 0.01000001 for a, b in zip(valid, valid[1:], strict=False)))
    self.assertGreater(valid[-1], 0.9)

  def test_near_zero_request_cannot_exit_limiter(self):
    h = Handoff()
    self.settle(h, 0)
    r = h.update(2.04, True, False, 2, True, False)
    self.assertLessEqual(r.gas, 0.01000001)

  def test_decreasing_request_passes_immediately(self):
    h = Handoff()
    self.settle(h, 0.5)
    self.assertEqual(h.update(2.04, True, False, -0.2, True, False).gas, -0.2)

  def test_pacing_eases_only_small_positive_rises_without_a_catch_up_jump(self):
    h = Handoff()
    self.settle(h, 0.)
    h.smooth_rise = True
    first = h.update(2.04, True, False, .03, True, False)
    self.assertAlmostEqual(first.gas, .005)
    self.assertEqual(first.state, "resume")
    h.smooth_rise = False
    self.assertAlmostEqual(h.update(2.06, True, False, .5, True, False).gas, .015)
    h.smooth_rise = True
    self.assertAlmostEqual(h.update(2.08, True, False, .5, True, False).gas, .025)
    self.assertEqual(h.update(2.10, True, False, .01, True, False).gas, .01)
    self.assertEqual(h.update(2.12, True, False, -.1, True, False).gas, -.1)

  def test_pacing_preserves_withdrawal_clearance_and_reaches_target(self):
    h = Handoff()
    h.smooth_rise = True
    self.settle(h, .15)
    self.assertEqual(h.update(2.04, True, True, .03, True, False).gas, -5.)
    self.assertEqual(h.update(2.06, True, False, .03, True, False, bounded_coast=True).gas, -5.)
    self.assertEqual(h.update(2.08, True, False, .03, True, False).gas, -5.)
    self.assertEqual(h.update(2.10, True, False, .03, True, False).gas, 0.)
    self.assertAlmostEqual(h.update(2.12, True, False, .03, True, False).gas, .005)
    for i in range(1, 9):
      actual = h.update(2.12 + .02 * i, True, False, .03, True, False)
    self.assertEqual(actual.gas, .03)
    self.assertEqual(actual.state, "drive")
    self.assertEqual(h.update(2.30, True, False, 0, True, False).gas, 0.)
    self.assertEqual(h.update(2.32, True, False, -5., True, False).gas, -5.)

  def test_negative_valid_request_is_not_sentinel(self):
    h = Handoff()
    rows = self.settle(h, -0.4)
    self.assertEqual(rows[-1].gas, -0.4)

  def test_reference_tracks_unmodified_ramp_across_loss_brake_and_rearm(self):
    original, paced = Handoff(), Handoff()
    changed = False
    for i, target in enumerate([0.] * 5 + [.15] * 14 + [.8] * 8 + [.09, .01, 0.] + [.03] * 14):
      paced.smooth_rise = i < 19 or i >= 30
      a, b = [h.update(i * .02, True, i == 35, target, True, False) for h in (original, paced)]
      if a.gas != b.gas:
        self.assertEqual(paced.unpaced_gas, a.gas)
        self.assertEqual(paced.unpaced_limited, a.state == "resume")
        self.assertTrue(0 <= b.gas < a.gas <= b.gas + .02000001)
        changed = True
      else:
        self.assertEqual(paced.unpaced_gas, 0.)
    self.assertTrue(changed)

  def test_last_pacing_step_can_round_to_the_same_float32_as_the_target(self):
    f = PacedFeedback(4., 7, 3, .1, .1, False, True, allocator_version=PRECHARGE_PROTOCOL_VERSION,
                      allocator_phase='engineRamp', pacing_version=PACING_VERSION, unpaced_gas=.1, unpaced_limited=False)
    self.assertFalse(freeze_integral(4.01, 7, 4, .16, .24, .24, 28., 'pid', f, enabled=True))

  def test_only_valid_pacing_receipts_preserve_the_ramp_comparison(self):
    f = PacedFeedback(4., 7, 3, .08, .06, False, True, allocator_version=PRECHARGE_PROTOCOL_VERSION,
                      allocator_phase='engineRamp', pacing_version=PACING_VERSION, unpaced_gas=.08, unpaced_limited=False)

    def frozen(receipt, speed=27.):
      return freeze_integral(4.01, 7, 4, .05, .08, .08, speed, 'pid', receipt, enabled=True)

    self.assertEqual(Feedback.decode(f.encode()), f)
    self.assertFalse(frozen(f))
    self.assertFalse(frozen(replace(f, unpaced_gas=.079999998)))
    # An outstanding ramp can outlast the highway gate. It cannot start a new trim.
    self.assertFalse(frozen(replace(f, unpaced_gas=.075, unpaced_limited=True), 18.98))
    for invalid in (replace(f, pacing_version=0), replace(f, sequence=0), replace(f, allocator_version=0),
                    replace(f, unpaced_gas=.075), replace(f, gas=.059), replace(f, unpaced_gas=float('nan')),
                    replace(f, reference_brake=True), replace(f, allocator_phase='release')):
      self.assertTrue(frozen(invalid))

  def test_missing_pitch_stopping_disengage_and_sentinel(self):
    for active, brake, target, pitch, stopping in [
      (False, False, 1, True, False),
      (True, False, 1, False, False),
      (True, False, 1, True, True),
      (True, False, -5, True, False),
    ]:
      h = Handoff()
      self.settle(h)
      self.assertEqual(h.update(2.04, active, brake, target, pitch, stopping).gas, -5)

  def test_bad_time_or_gap_requalifies(self):
    for t in [2.02, 2.0, 3.0, float("nan")]:
      h = Handoff()
      self.settle(h)
      self.assertEqual(h.update(t, True, False, 1, True, False).gas, -5)

  def test_nonfinite_or_out_of_range_target_is_inactive(self):
    for target in [float("nan"), float("inf"), -1, 2.1]:
      self.assertEqual(Handoff().update(0.02, True, False, target, True, False).gas, -5)

  def test_brake_toggle_requalifies(self):
    h = Handoff()
    self.settle(h)
    h.update(2.04, True, True, 0.2, True, False)
    self.assertEqual(h.update(2.06, True, False, 0.2, True, False).gas, -5)
    self.assertEqual(h.update(2.08, True, False, 0.2, True, False).gas, 0)

  def test_qualification_uses_elapsed_time(self):
    h = Handoff(qualify_s=0.06)
    self.assertEqual(h.update(1, True, False, 1, True, False).gas, -5)
    self.assertEqual(h.update(1.02, True, False, 1, True, False).gas, -5)
    self.assertEqual(h.update(1.04, True, False, 1, True, False).gas, -5)
    self.assertEqual(h.update(1.06, True, False, 1, True, False).gas, 0)


if __name__ == "__main__":
  unittest.main()
