from types import SimpleNamespace as NS
import math

import pytest
from opendbc.car.ford.lateral_angle import AngleLateralResult
from opendbc.car.ford.lateral_angle_steady_curve import SteadyCurveRelief


def model(rates):
  return NS(orientationRate=NS(t=[0., .25, .5, .75, 1., 1.25], z=rates), velocity=NS(x=[30.] * 6))


class Fixture:
  def __init__(self, direction=1, *, mph=65., demand=1., measured=1.15):
    self.direction = direction
    self.speed = .44704 * mph
    self.demand = demand
    self.measured = measured
    self.policy = NS(model=model([direction * .03] * 6), model_ns=0, human_turn_active=False, latest_evidence=None)
    self.state = NS(vEgo=self.speed, vEgoRaw=self.speed, cruiseState=NS(enabled=True), vehicleSensorsInvalid=False,
                    steeringPressed=False, brakePressed=False, gasPressed=False, leftBlinker=False, rightBlinker=False)
    self.control = NS(latActive=True)
    self.relief = SteadyCurveRelief()
    self.yaw_dps = -direction * math.degrees(self.measured / self.speed)
    self.unsaturated = True
    self.yaw_age = self.sat_age = 0
    self.wheel_excess = 1.
    self.generation = 0
    self.relief.read_inputs = lambda: (self.now - self.sat_age, self.unsaturated, self.now - self.yaw_age, self.yaw_dps)
    self.now = 1_000_000_000
    self.path = direction * .05

  def step(self, *, valid=True):
    self.now += 50_000_000
    self.policy.model_ns = self.now
    self.policy.latest_evidence = dict(t=self.now, stamps=(self.now,) * 3, k=self.direction * self.demand / self.speed ** 2,
                                      actual=self.direction * (2. + self.wheel_excess), target=self.direction * 2.,
                                      yaw=self.direction * self.measured / self.speed, generation=self.generation) if valid else None
    result = self.relief.apply(AngleLateralResult(self.path, .00077), self.policy, self.control, self.state)
    assert result.shadow_curvature == .00077
    return result.path_angle


@pytest.mark.parametrize('direction', [-1, 1])
def test_single_count_requires_steady_history_and_preview(direction):
  f = Fixture(direction)
  for _ in range(34):
    assert f.step() == f.path
  assert [f.step() for _ in range(8)][-1] == pytest.approx(f.path - direction * .0005)
  for forecast in ([.03, .03, .032, .03, .03, .03], [.03, .03, .03, -.03, .03, .03], [.03] * 5 + [math.nan]):
    f.policy.model = model([direction * rate for rate in forecast])
    assert f.step() == f.path


@pytest.mark.parametrize('fault', ['stale_yaw', 'sensor_fault', 'stale_saturation', 'saturation', 'generation', 'no_cruise', 'bad_pinion',
                                    'uncorroborated', 'stale_policy_evidence', 'below_band', 'above_band', 'lost_model'])
def test_interrupted_evidence_requires_fresh_history(fault):
  f = Fixture()
  for _ in range(45):
    f.step()
  if fault == 'stale_yaw':
    f.yaw_age = 100_000_000
  elif fault == 'sensor_fault':
    f.yaw_dps = 4094 * .03663 - 75.
  elif fault == 'stale_saturation':
    f.sat_age = 100_000_000
  elif fault == 'saturation':
    f.unsaturated = False
  elif fault == 'generation':
    f.generation += 1
  elif fault == 'no_cruise':
    f.state.cruiseState.enabled = False
  elif fault == 'bad_pinion':
    f.state.vehicleSensorsInvalid = True
  elif fault == 'uncorroborated':
    f.yaw_dps = 0.
  elif fault == 'below_band':
    f.state.vEgo = 62.99 * .44704
  elif fault == 'above_band':
    f.state.vEgo = 66.01 * .44704
  elif fault == 'lost_model':
    f.policy.model = None
  assert f.step(valid=fault != 'stale_policy_evidence') == f.path


@pytest.mark.parametrize('direction', [-1, 1])
def test_exit_at_baseline_rate_and_inactive_neutral(direction):
  f = Fixture(direction)
  for _ in range(45):
    previous = f.step()
  f.unsaturated = False
  f.path += direction * .009
  output = f.step()
  assert output == pytest.approx(previous + direction * .009)
  assert abs(output) < abs(f.path)
  assert f.step() == f.path
  f.control.latActive = False
  f.path = 0.
  assert f.step(valid=False) == 0.

@pytest.mark.parametrize('field', ['steeringPressed', 'brakePressed', 'gasPressed', 'leftBlinker', 'rightBlinker', 'latActive', 'vEgoRaw', 'vEgo'])
def test_driver_controls_invalid_speed_and_disable_return_immediately_during_handoff(field):
  f = Fixture()
  for _ in range(45):
    previous = f.step()
  if field == 'latActive':
    f.control.latActive = False
  elif field in ('vEgo', 'vEgoRaw'):
    setattr(f.state, field, math.nan)
  else:
    setattr(f.state, field, True)
  f.path += .009
  assert f.step() == f.path
  assert not f.relief.history and not f.relief.handoff
  # Immediate return to the original path can cost one count above the
  # baseline's own full soft slew, inside the Ford integer safety allowance.
  assert round((f.path - previous) / .0005) == 19


def test_baseline_discontinuity_during_release_cannot_grow_trim():
  f = Fixture()
  for _ in range(45):
    f.step()
  f.unsaturated = False
  f.path += .025
  assert f.step() == f.path

@pytest.mark.parametrize('mph', [63., 66.])
def test_entire_history_must_be_inside_inclusive_speed_band(mph):
  f = Fixture()
  f.state.vEgo = (62.99 if mph == 63. else 66.01) * .44704
  for _ in range(45):
    assert f.step() == f.path
  f.state.vEgo = f.state.vEgoRaw = mph * .44704
  for _ in range(34):
    assert f.step() == f.path
  assert [f.step() for _ in range(10)][-1] == pytest.approx(f.path - .0005)


def test_crossing_above_band_stops_accrual_and_only_slew_limited_release_survives():
  f = Fixture()
  for _ in range(45):
    previous = f.step()
  f.state.vEgo = f.state.vEgoRaw = 66.01 * .44704
  f.path += .009
  assert f.step() == pytest.approx(previous + .009)
  assert not f.relief.history and not f.relief.demands
  assert f.step() == f.path

@pytest.mark.parametrize('direction', [-1, 1])
def test_loaded_bend_requires_fresh_history_and_ends_before_51_mph(direction):
  f = Fixture(direction, mph=50., demand=2., measured=2.25)
  for _ in range(34):
    assert f.step() == f.path
  assert [f.step() for _ in range(8)][-1] == pytest.approx(f.path - direction * .0005)
  f.state.vEgoRaw = 51. * .44704
  assert f.step() == f.path
  assert not f.relief.history and not f.relief.handoff
  f.state.vEgoRaw = f.speed
  for _ in range(34):
    assert f.step() == f.path
  assert [f.step() for _ in range(8)][-1] == pytest.approx(f.path - direction * .0005)


@pytest.mark.parametrize(('mph', 'demand', 'measured'), [(46.99, 2., 2.3), (51., 2., 2.3), (50., 1.4, 1.7),
                                                         (50., 2.8, 3.1), (50., 2., 2.04)])
def test_loaded_bend_leaves_other_speeds_loads_and_small_errors_untouched(mph, demand, measured):
  f = Fixture(mph=mph, demand=demand, measured=measured)
  for _ in range(45):
    assert f.step() == f.path


@pytest.mark.parametrize('direction', [-1, 1])
def test_stronger_loaded_bend_evidence_allows_earlier_single_count(direction):
  f = Fixture(direction, mph=49., demand=1.65, measured=1.90)
  f.wheel_excess = 2.
  early = [f.step() for _ in range(28)]
  assert early[:20] == [f.path] * 20
  assert early[-1] == pytest.approx(f.path - direction * .0005)
  assert all(abs(value - f.path) < .000501 for value in early)
  f.state.leftBlinker = True
  assert f.step() == f.path
  assert not f.relief.history


@pytest.mark.parametrize('fault', ['wheel', 'gyro', 'ford', 'disagree', 'tighten', 'sat', 'band', 'freshness', 'generation'])
def test_earlier_loaded_bend_requires_corroboration_and_valid_context(fault):
  f = Fixture(mph=49., demand=1.65, measured=1.90)
  f.wheel_excess = 2.
  for _ in range(26):
    f.step()
  if fault == 'wheel':
    f.wheel_excess = 1.
  elif fault == 'gyro':
    f.measured = 1.69
  elif fault == 'ford':
    f.yaw_dps = -math.degrees(1.69 / f.speed)
  elif fault == 'disagree':
    f.yaw_dps = -math.degrees(2.14 / f.speed)
  elif fault == 'tighten':
    f.policy.model = model([.03, .03, .04, .04, .04, .05])
  elif fault == 'sat':
    f.unsaturated = False
  elif fault == 'band':
    f.state.vEgoRaw = 51. * .44704
  elif fault == 'freshness':
    f.yaw_age = 100_000_000
  else:
    f.generation += 1
  assert f.step() == f.path


def highway_fixture(direction=1):
  f = Fixture(direction, mph=74.)
  m = f.policy.model
  m.meta = NS(laneChangeState='off')
  m.laneLines = [None] * 4
  m.laneLineProbs = [0., .95, .95, 0.]
  return f


@pytest.mark.parametrize('direction', [-1, 1])
def test_steady_highway_bend_skips_new_movement_and_can_hold_one_outward_count(direction):
  f = highway_fixture(direction)
  for _ in range(60):
    assert f.step() == f.path
  before = f.path
  f.path += direction * .0005
  assert f.step() == pytest.approx(before)
  f.path = before
  assert f.step() == before


@pytest.mark.parametrize('blocker', ['raw_speed', 'confidence', 'planner_lane_change', 'blinker', 'preview', 'same_gyro_receipt'])
def test_highway_hold_clears_at_boundaries_or_uncertain_evidence(blocker):
  f = highway_fixture()
  for _ in range(60):
    assert f.step() == f.path
  if blocker == 'raw_speed':
    f.state.vEgoRaw = 76 * .44704
  elif blocker == 'confidence':
    f.policy.model.laneLineProbs[2] = .7
  elif blocker == 'planner_lane_change':
    f.policy.model.meta.laneChangeState = 'laneChangeStarting'
  elif blocker == 'blinker':
    f.state.leftBlinker = True
  elif blocker == 'preview':
    f.policy.model.orientationRate.z[-1] *= .7
  else:
    f.yaw_age = 50_000_000
  f.path += .0005
  assert f.step() == f.path


def test_incomplete_highway_motion_receipt_clears_history():
  f = highway_fixture()
  for _ in range(60):
    f.step()
  f.policy.latest_evidence['stamps'] = (f.now, f.now)
  assert not f.relief.confirmed(f.path, f.policy, f.state)
  assert not f.relief.history
