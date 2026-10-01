from src.road import MergeRoad
from src.funnel.margin import NoMargin
from src.sim.loop import run, Start, LoopConfig
from src.sim.latency import LatencyModel


class ZeroTrackingBound:
    arm = 'C'
    profile = NoMargin().profile
    tracking_profile = NoMargin().profile


def test_executed_prefix_diagnostic_uses_temporal_error_and_zero_delay():
    log = run(MergeRoad(), Start(40., -3.5, 20.),
              LoopConfig(t_max=.4, latency=LatencyModel(mode='zero'), record_tracking_coverage=True),
              margin_policy=ZeroTrackingBound())
    rows = log.tracking_coverage_frames
    assert len(rows) == len(log.frames['t'])
    assert rows[0]['lateral_temporal_error_m'] == 0.
    assert all(r['tracking_lateral_bound_m'] == 0. for r in rows)
    assert any(r['lateral_exceeded'] for r in rows)
    assert all('executed_prefix' in r['scope'] for r in rows)


def test_unavailable_tracking_component_is_not_reported_as_zero():
    log = run(MergeRoad(), Start(40., -3.5, 20.),
              LoopConfig(t_max=.1, latency=LatencyModel(mode='zero'), record_tracking_coverage=True),
              margin_policy=NoMargin())
    assert all(r['tracking_lateral_bound_m'] is None and r['lateral_exceeded'] is None
               for r in log.tracking_coverage_frames)
