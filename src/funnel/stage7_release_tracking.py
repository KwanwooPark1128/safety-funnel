"""Controlled noisy-start and delayed-release experiment, without replanning."""
from __future__ import annotations
import numpy as np
from ..model.params import REFERENCE_CAR
from ..sim.plant import Plant
from ..sim.sensor import Sensor, NOISE_LEVELS
from ..tracker import Reference, SpeedController, StanleyGains, stanley

DELAYS = (0., .1, .25)

def holding_reference(road, observed_state, horizon):
    """Map-defined dropping-lane centre, observed longitudinal speed/position."""
    s0, _ = road.to_frenet(float(observed_state[0]), float(observed_state[1]))
    v = float(np.hypot(observed_state[3], observed_state[4]))
    t = np.arange(0., horizon + .020001, .02)
    s = s0 + v*t
    return Reference(0., t, s, np.full_like(t, road.dropping.d_center),
                     np.full_like(t,v), np.zeros_like(t),
                     np.asarray(road.lane_heading(s)), np.zeros_like(t))

def release_rollout(road, sampled, true_initial, observed_initial, noise, seed, delay):
    if delay not in DELAYS:
        raise ValueError('only preregistered delays supported')
    p=REFERENCE_CAR; h=.005; every=4
    ref=Reference.from_sampled(sampled,t0=0.)
    end=float(sampled.t[-1])+max(DELAYS)
    hold=holding_reference(road,observed_initial,end)
    plant=Plant();plant.reset(np.asarray(true_initial,dtype=float),delta0=0.)
    sensor=Sensor(NOISE_LEVELS[noise],seed,.02)
    first=sensor.measure(plant.x)
    if not np.array_equal(first,observed_initial):
        raise ValueError('planner and rollout initial sensor stream differ')
    speed=SpeedController(p); gains=StanleyGains()
    ticks=int(round(delay/h)); n=int(np.ceil(end/.02))*every
    rows=[]; a_cmd=delta_cmd=0.
    for k in range(n+1):
        if k%every==0:
            t=k*h;obs=sensor.measure(plant.x)
            active=ref if k>=ticks else hold
            delta_cmd=stanley(obs,active,road,p,gains).delta_cmd
            a_cmd,_=speed(obs[3],active,t,.02)
            s,d=road.to_frenet(float(plant.x[0]),float(plant.x[1]))
            sr,_,_=ref.at_time(t)
            dr=float(np.interp(t,sampled.t,sampled.d))
            rows.append((t,s-sr,d-dr,k>=ticks))
        if k<n:plant.step(a_cmd,delta_cmd)
    arr=np.asarray(rows,dtype=float)
    if not np.all(np.isfinite(arr)):raise ValueError('nonfinite rollout')
    return dict(delay_s=delay,release_tick=ticks,first_active_tracker_s=float(np.ceil(ticks/every)*.02),
        reference_t0_s=0.,evaluation_end_s=float(arr[-1,0]),
        t_s=arr[:,0].tolist(),signed_lon_m=arr[:,1].tolist(),signed_lat_m=arr[:,2].tolist(),
        score_lon_m=float(np.max(np.abs(arr[:,1]))),score_lat_m=float(np.max(np.abs(arr[:,2]))))
