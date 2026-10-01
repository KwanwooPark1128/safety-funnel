import numpy as np
import pytest
from src.sim.loop import LoopLog


def test_all_computed_timing_includes_unreleased_and_excludes_forced_fallback():
    log = LoopLog(frames={'e_lat': np.array([0.]), 'e_lon': np.array([0.])},
        plans=[{'wall_s': .01, 'latency_s': 0., 'planner_fallback': False},
               {'wall_s': .001, 'latency_s': 0., 'planner_fallback': False, 'forced_fallback': True}],
        outcome='timeout', void=False, deadline_misses=0, fallbacks=1, reinits=0,
        t_end=0., s_merged=None, unreleased_plans=[{'wall_s':10.}], planner_period_s=.1)
    summary = log.summary()
    assert summary['computed_planning_wall_count'] == 2
    assert summary['computed_planning_wall_s_p99'] == pytest.approx(9.9001)
    assert summary['computed_planning_calls_above_period'] == 1
    assert 'released_rows_only' in summary['wall_s_p99_scope']
