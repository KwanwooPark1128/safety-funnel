"""Planners. Design doc v2.1 Sections 1.2, 2.3, 3.1.

Both planners expose the SAME interface so the closed loop can swap them without
knowing which is in place -- otherwise the comparison measures two harnesses
rather than two formulations.

    solve(x0, reference, obstacles) -> (trajectory, diagnostics)

`diagnostics` must carry, per solve: t_assemble, t_solve (separately -- design
doc 1.4d), iteration count, feasibility, and the active constraint set.

Planned contents:
    point_mass_qp.py   week 3   QP / SOCP over the double integrator; the funnel
                                constraints from src/funnel/ are layered on in
                                week 5-6 and wrapped in an SCP loop
    bicycle_rti.py     week 7   baseline C. Real-time-iteration SQP: CasADi for
                                the Jacobians, ONE warm-started OSQP solve per
                                step. Not IPOPT -- an interior-point NLP solver
                                is not a real-time MPC solver, and comparing
                                against one would make the headline speedup an
                                artefact of solver choice (design doc 2.3).
    bicycle_nlp_ref.py week 7   full IPOPT solve, used only to check that the RTI
                                solution tracks the true NLP optimum.
"""
