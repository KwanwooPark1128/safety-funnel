"""exiD-summary population draws keep the declared fit support and RNG contract."""
from __future__ import annotations

import numpy as np

from src.traffic.population import sample_idm_params


def test_driver_draws_are_reproducible_and_within_fitted_search_box():
    a = np.random.default_rng(17)
    b = np.random.default_rng(17)
    draws_a = [sample_idm_params(a) for _ in range(100)]
    draws_b = [sample_idm_params(b) for _ in range(100)]

    assert draws_a == draws_b
    assert all(10.0 <= p.v0 <= 50.0 and 0.3 <= p.T <= 3.5
               and 0.2 <= p.a <= 5.0 and 0.3 <= p.b <= 6.0
               and p.s0 == 2.0 and p.delta == 4.0 for p in draws_a)
    assert len({p.T for p in draws_a}) > 1
