import json
import numpy as np
import pytest

from src.eval.actual_constraints import audit_actual_constraints
from src.model.frames import footprint_corners
from src.model.params import REFERENCE_CAR as p
from src.road import MergeRoad
from src.road.curve import Segment


def frames(n=5):
    t = np.arange(n)*.02
    return dict(t=t, X=40.+10.*t, Y=np.zeros(n), psi=np.zeros(n),
                vx=np.full(n, 10.), vy=np.zeros(n), r=np.zeros(n),
                delta=np.zeros(n), a=np.zeros(n))


def test_straight_constant_speed_diagnostic_is_json_safe():
    result = audit_actual_constraints(frames(), MergeRoad())
    assert result['status'] == 'NO_VIOLATION_OBSERVED'
    assert result['all_checks_evaluated']
    assert result['plant_validity']['below_floor_samples'] == 0
    json.dumps(result, allow_nan=False)


def test_rotating_frame_inertial_acceleration_and_friction():
    f = frames()
    f['r'][:] = 1.
    f['vy'][:] = 2.
    result = audit_actual_constraints(f, MergeRoad())
    assert result['metrics']['inertial_body_longitudinal_acceleration_mps2']['minimum'] == pytest.approx(-2.)
    assert result['metrics']['abs_inertial_body_lateral_acceleration_mps2']['maximum'] == pytest.approx(10.)
    assert 'inertial_acceleration_norm_mps2' in result['failed_checks']


def test_steering_rate_and_actuator_limits_are_separate():
    f = frames()
    f['delta'] = f['t']
    f['a'][:] = p.a_max + 1.
    result = audit_actual_constraints(f, MergeRoad())
    assert result['metrics']['abs_steering_rate_radps']['maximum'] == pytest.approx(1.)
    assert 'abs_steering_rate_radps' in result['failed_checks']
    assert 'actuator_acceleration_mps2' in result['failed_checks']
    assert 'inertial_body_longitudinal_acceleration_mps2' not in result['failed_checks']


def test_drop_edge_crossing_detects_violation_missed_by_four_corners():
    road = MergeRoad()
    f = frames()
    f['X'][:] = road.drop_at - 1.
    f['Y'][:] = -2.
    f['psi'][:] = np.pi/4
    c = footprint_corners(f['X'], f['Y'], f['psi'], p)
    assert np.all(c[:, :, 1] >= road.right_edge_at(c[:, :, 0]))
    result = audit_actual_constraints(f, road)
    assert result['metrics']['road_footprint_clearance_m']['violation_samples'] == 5


def test_front_overhang_beyond_drop_detected_before_cog_drop():
    road = MergeRoad()
    f = frames()
    f['X'][:] = road.drop_at - 1.
    f['Y'][:] = road.dropping.d_center
    result = audit_actual_constraints(f, road)
    assert 'road_footprint_clearance_m' in result['failed_checks']


def test_low_speed_is_applicability_limit_not_upper_speed_violation():
    f = frames()
    f['vx'][:] = 2.
    result = audit_actual_constraints(f, MergeRoad())
    assert result['plant_validity']['below_floor_samples'] == 5
    assert result['metrics']['speed_mps']['violation_samples'] == 0


def test_stop_has_no_fabricated_curvature():
    f = frames()
    f['vx'][:] = 0.
    result = audit_actual_constraints(f, MergeRoad())
    assert result['metrics']['abs_course_curvature_per_m']['status'] == 'NOT_EVALUATED'
    assert not result['all_checks_evaluated']
    json.dumps(result, allow_nan=False)


def test_course_curvature_includes_body_sideslip_course_change():
    f = frames()
    f['psi'] = .1*f['t']
    f['vy'] = 10.*np.tan(.2*f['t'])
    result = audit_actual_constraints(f, MergeRoad())
    assert result['metrics']['abs_course_curvature_per_m']['maximum'] == pytest.approx(.03)


def test_curved_geometry_explicitly_unavailable():
    road = MergeRoad(segments=[Segment(400., radius=500.)])
    result = audit_actual_constraints(frames(), road)
    assert result['metrics']['road_footprint_clearance_m']['reason'] == 'unsupported_curved_road_geometry'
    assert not result['all_checks_evaluated']


@pytest.mark.parametrize('kind', ['short', 'nan', 'duplicate_time', 'missing', 'shape'])
def test_invalid_or_insufficient_frames_not_evaluated(kind):
    f = frames(2 if kind == 'short' else 5)
    if kind == 'nan': f['vx'][1] = np.nan
    if kind == 'duplicate_time': f['t'][1] = f['t'][0]
    if kind == 'missing': del f['a']
    if kind == 'shape': f['r'] = np.zeros(2)
    result = audit_actual_constraints(f, MergeRoad())
    assert result['status'] == 'NOT_EVALUATED'
    assert not result['metrics']


@pytest.mark.parametrize('malformed', [None, 1., [], 'unavailable'])
def test_nonmapping_frames_explicitly_not_evaluated(malformed):
    result = audit_actual_constraints(malformed, MergeRoad())
    assert result['status'] == 'NOT_EVALUATED'
    assert result['reason'] == 'frames_not_mapping'


@pytest.mark.parametrize('field', ['t', 'vx'])
def test_scalar_frame_field_explicitly_not_evaluated(field):
    f = frames()
    f[field] = 1.
    result = audit_actual_constraints(f, MergeRoad())
    assert result['status'] == 'NOT_EVALUATED'
    assert result['reason'] == ('invalid_time_shape' if field == 't' else 'mismatched_frame_shapes')
