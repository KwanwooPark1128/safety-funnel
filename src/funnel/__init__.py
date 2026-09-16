"""Safety funnel -- the contribution. Design doc v2.1 Sections 0.2, 1.2c, 2.3.

The funnel is the validity envelope of the dynamics the planner left out, written
as constraints on the planner it left them out of. Concretely: the kinematic
bicycle is only a consistent model while |a_lat| <= 0.5*mu*g (Polack 2017), and
that is exactly the bound we impose on the point mass.

Seven constraints, all linear once the reference speed profile v_bar and heading
psi_bar are held fixed -- which is what makes each SCP subproblem a QP:

    curvature        |a_lat| <= kappa_max * v_bar_k^2
    lateral accel    |a_lat| <= 0.5 * mu * g
    friction circle  ax^2 + ay^2 <= (mu g)^2      -> 16-gon inner approximation
    nonholonomic     v_k . n_hat(psi_bar_k) = 0
    steering rate    |kappa_{k+1} - kappa_k| <= kappa_dot_max * dt
    speed trust reg  |v_k - v_bar_k| <= Delta
    low-speed head   |psi_{k+1} - psi_k| <= kappa_max * v_bar_k * dt

The last four are v2.1 additions. Without the steering-rate limit the plant's
80 ms steering lag cannot follow the plan and S3 (funnel departure <= 5%) fails;
without the trust region the funnel guarantees nothing between SCP iterations.

Fixing v_bar is what removes the nonconvexity, and re-reading it from the
solution is what makes this SCP. Note that SCP and the baseline's SQP are the
same algorithm with the nonlinearity in different places -- so the honest claim
is about the tail of the latency distribution, not a raw speed multiple
(design doc 2.3).

Planned contents:
    constraints.py   week 5   build the rows above for a given v_bar, psi_bar
    scp.py           week 6   the outer loop. Port trust-region management,
                              virtual control and the ratio test from
                              projects/scp-demo rather than rewriting them.
    departure.py     week 8   measure and CLASSIFY funnel departure by cause
                              (trust-region breach / steering rate / polygon
                              approximation), so a failed S3 says why.
"""
