"""D tracking measurement with body/course coordinates kept separate."""
from __future__ import annotations
import numpy as np
from .characterise import Deviation
from ..model.params import REFERENCE_CAR
from ..sim.plant import Plant,PlantConfig
from ..sim.sensor import Sensor
from ..tracker import Reference,SpeedController,StanleyGains,stanley

def track_d_plan(road,sam,noise,seed,p=REFERENCE_CAR,plant_cfg=PlantConfig(),
                 gains=StanleyGains(),plant_hz=200.,tracker_hz=50.):
    c=sam.candidate
    if getattr(c,'representation',None)!='bicycle_nlp_rk4':
        raise ValueError('D measurement requires actual NLP trajectory')
    ref=Reference.from_sampled(sam,t0=0.);plant=Plant(p,plant_cfg)
    delta0=float(c.delta[0]);beta0=np.arctan(p.lr/p.L*np.tan(delta0));v0=float(sam.v[0])
    plant.reset([float(sam.x[0]),float(sam.y[0]),float(c.body_heading[0]),
                 v0*np.cos(beta0),v0*np.sin(beta0),v0*np.cos(beta0)*np.tan(delta0)/p.L],delta0=delta0)
    every=int(round(plant_hz/tracker_hz));h=1./plant_hz
    sensor=Sensor(noise,seed,every*h);speed=SpeedController(p)
    n=int(round(float(sam.t[-1])*plant_hz));tt=[];lat=[];lon=[];a_cmd=delta_cmd=0.
    for k in range(n+1):
        if k%every==0:
            t=k*h;obs=sensor.measure(plant.x)
            delta_cmd=stanley(obs,ref,road,p,gains).delta_cmd
            a_cmd,_=speed(obs[3],ref,t,every*h)
            s,d=road.to_frenet(float(plant.x[0]),float(plant.x[1]))
            s_plan,_,_=ref.at_time(t);d_plan,_,_=ref.at_s(s)
            tt.append(t);lat.append(d-d_plan);lon.append(s-s_plan)
        plant.step(a_cmd,delta_cmd)
    return Deviation(np.array(tt),np.array(lat),np.array(lon))
