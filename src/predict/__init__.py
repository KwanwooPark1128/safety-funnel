"""Prediction of mainline vehicles. Design doc v6.0 Section 3.2.

The planner needs to know where the other cars will be. It rolls them forward
under IDM -- the same model the simulator uses to drive them.

THAT IS A CHEAT, AND IT IS REMOVED HERE. If the ego predicts with the traffic's
own parameters it knows the future exactly, which no real system does and which
an examiner will notice immediately. The ego is therefore given PERTURBED
parameters: it knows that mainline drivers follow something like IDM, but not
each driver's desired headway, comfortable deceleration, or courtesy.

The perturbation width comes from the fitted spread in exiD, not from a number
we chose -- the ego's uncertainty about a driver is the population spread of
real drivers.

This is deliberately the cheap version. Measuring the resulting prediction-error
distribution and folding it into the margin as a second source is the natural
next step, and it is NOT committed: it needs the predictor and the traffic to
exist first, so it is a decision for week 7 once there is something to measure.
What is committed now is removing the perfect-information cheat.

Planned contents:
    rollout.py   week 6   IDM forward simulation under perturbed parameters
    error.py     week 7   measured prediction error by horizon, for the report
                          and, if week 7 says yes, for the margin
