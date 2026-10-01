"""Arm D: CoG kinematic bicycle, RK4 direct multiple shooting with stock IPOPT.

Straight-road prototype. Solver success is followed by independent NumPy RK4
residual, footprint, actuator, friction and dense intersample traffic checks.
This module does not invoke point-mass search as a substitute for failed solves.
"""
from __future__ import annotations
from dataclasses import dataclass, field
from typing import Any
import time
import numpy as np
import casadi as ca
from ..model.params import REFERENCE_CAR, VehicleParams
from ..traffic.actors import TrafficActor
from ..model.frames import lateral_half_extent, longitudinal_extents
from ..funnel.margin import NoMargin
from .candidates import Sampled, CandidateGrid
from .search import Plan, Diagnostics, fallback_plan
from .cost import evaluate, CostWeights
from .envelope import Envelope
from .interactions import check_candidate_clearance
from .gap_events import candidate_target_lane_gap
from .gap_audit import ActorCheckTrace, summarize_gap_checks

@dataclass(frozen=True)
class NlpConfig:
    node_dt: float = 0.2
    max_iter: int = 200
    max_cpu_time_s: float = 10.0
    tolerance: float = 1e-6
    residual_tolerance: float = 2e-5
    safety_padding_m: float = 0.15
    speed_floor_mps: float = 1.0
    warm_start: bool = True

    def __post_init__(self):
        values=(self.node_dt,self.max_cpu_time_s,self.tolerance,self.residual_tolerance,self.speed_floor_mps)
        if any(not np.isfinite(x) or x<=0 for x in values) or self.max_iter < 1:
            raise ValueError('positive finite numerical settings required')
        if not np.isfinite(self.safety_padding_m) or self.safety_padding_m<0:
            raise ValueError('safety_padding_m must be finite and nonnegative')

@dataclass(frozen=True)
class NlpDiagnostics(Diagnostics):
    nlp_attempts: tuple[dict, ...] = ()
    nlp_status: str = 'uncalibrated_prototype'
    nlp_constraint_scope: str = 'straight_road_rk4_dense_bound_not_formal_proof'
    nlp_total_wall_s: float = 0.0
    nlp_calibration_source_sha256: str | None = None
    nlp_backend: str = 'NlpPlanner'
    def as_row(self):
        row = super().as_row()
        row['gap_candidate_index_basis']='nlp_terminal_option_order'
        row.update(nlp_attempts=list(self.nlp_attempts), nlp_status=self.nlp_status,
                   nlp_constraint_scope=self.nlp_constraint_scope,
                   nlp_total_wall_s=self.nlp_total_wall_s,
                   nlp_calibration_source_sha256=self.nlp_calibration_source_sha256,
                   nlp_backend=self.nlp_backend)
        iterations=[item.get('iterations') for item in self.nlp_attempts]
        row['nlp_solver_iterations_total']=(sum(iterations) if all(isinstance(x,(int,float)) for x in iterations) else None)
        row['nlp_graph_build_count']=sum(not item.get('nlp_graph_cache_reused',False) for item in self.nlp_attempts)
        row['nlp_solver_failure_count']=sum(not item.get('solver_success',False) for item in self.nlp_attempts)
        return row

@dataclass
class _Path:
    target_lane: Any
    ss: np.ndarray
    ds: np.ndarray
    slopes: np.ndarray
    second: np.ndarray
    s_complete: float
    @property
    def s0(self): return float(self.ss[0])
    @property
    def L(self): return max(self.s_complete-self.s0, 1e-6)
    def d_of(self,s): return np.interp(s,self.ss,self.ds)
    def slope_of(self,s): return np.interp(s,self.ss,self.slopes)
    def curvature_rate_of(self,s): return np.interp(s,self.ss,self.second)

@dataclass
class _Speed:
    ts: np.ndarray
    ss: np.ndarray
    vs: np.ndarray
    acc: np.ndarray
    @property
    def T(self): return float(self.ts[-1])
    def s_of(self,t): return np.interp(t,self.ts,self.ss)
    def v_of(self,t): return np.interp(t,self.ts,self.vs)
    def a_of(self,t): return np.interp(t,self.ts,self.acc)

@dataclass
class NlpCandidate:
    path: _Path
    speed: _Speed
    body_heading: np.ndarray
    delta: np.ndarray
    state_nodes: np.ndarray
    controls: np.ndarray
    node_times: np.ndarray
    representation: str = 'bicycle_nlp_rk4'


def dynamics_numpy(x,u,p=REFERENCE_CAR):
    """CoG speed, body heading and steering state; equivalent rear-axle bicycle."""
    beta=np.arctan(p.lr/p.L*np.tan(x[4]))
    return np.array([x[3]*np.cos(x[2]+beta),x[3]*np.sin(x[2]+beta),
                     x[3]*np.cos(beta)*np.tan(x[4])/p.L,u[0],u[1]])

def rk4_numpy(x,u,h,p=REFERENCE_CAR):
    f=lambda z:dynamics_numpy(z,u,p)
    k1=f(x);k2=f(x+h*k1/2);k3=f(x+h*k2/2);k4=f(x+h*k3)
    return x+h*(k1+2*k2+2*k3+k4)/6


def _sample(nodes,controls,tn,road,lane,dt,p):
    t=np.unique(np.round(np.r_[np.arange(0,tn[-1],dt),tn,tn[-1]],12))
    idx=np.minimum(np.searchsorted(tn,t,side='right')-1,len(controls)-1)
    idx=np.maximum(idx,0)
    xx=np.array([rk4_numpy(nodes[k],controls[k],float(q-tn[k]),p) for q,k in zip(t,idx)])
    a=controls[idx,0]; omega=controls[idx,1]
    beta=np.arctan(p.lr/p.L*np.tan(xx[:,4]))
    course=xx[:,2]+beta
    db=(p.lr/p.L)/(np.cos(xx[:,4])**2*(1+(p.lr/p.L*np.tan(xx[:,4]))**2))*omega
    yawrate=xx[:,3]*np.cos(beta)*np.tan(xx[:,4])/p.L
    curvature=(yawrate+db)/np.maximum(xx[:,3],1e-8)
    alat=xx[:,3]**2*curvature
    slope=np.tan(course)
    second=curvature*(1+slope*slope)**1.5
    complete=np.flatnonzero((np.abs(xx[:,1]-lane.d_center)<0.1)&(np.abs(course)<0.03))
    done=float(xx[complete[0],0]) if len(complete) else float(xx[-1,0])
    cand=NlpCandidate(_Path(lane,xx[:,0],xx[:,1],slope,second,done),
                      _Speed(t,xx[:,0],xx[:,3],a),xx[:,2],xx[:,4],nodes,controls,tn)
    return Sampled(t=t,s=xx[:,0],d=xx[:,1],v=xx[:,3],a_lon=a,
                   jerk=np.gradient(a,t),kappa=curvature,kappa_rate=np.gradient(curvature,t),
                   a_lat=alat,a_lat_rate=np.gradient(alat,t),x=xx[:,0],y=xx[:,1],
                   psi=course,psi_rel=course,candidate=cand)


def validate_trajectory(sam,road,traffic,profile,p=REFERENCE_CAR,tolerance=None,record=False,*,config=None,initial_state=None):
    """Independent discrete dynamics and conservative per-dense-interval checks.

    Constant controls, monotonic steering and speed imply bounded yaw and
    translation rates. Nearest-endpoint rate enclosures bound CoG and rotated
    footprint; numerical RK4 truncation remains outside formal certification.
    """
    cfg=config or NlpConfig()
    if not isinstance(cfg,NlpConfig): raise TypeError('config must be NlpConfig')
    tolerance=cfg.residual_tolerance if tolerance is None else float(tolerance)
    if not np.isfinite(tolerance) or tolerance<0: raise ValueError('nonnegative finite validation tolerance required')
    c=sam.candidate
    expected=None if initial_state is None else np.asarray(initial_state,dtype=float)
    if expected is not None and (expected.shape!=(5,) or not np.all(np.isfinite(expected))):
        raise ValueError('initial_state must be finite CoG [s,d,body_heading,v,delta]')
    initial_sample=np.array([sam.s[0],sam.d[0],c.body_heading[0],sam.v[0],c.delta[0]])
    initial_output_residual=float(np.max(np.abs(initial_sample-c.state_nodes[0])))
    initial_requested_residual=None if expected is None else float(np.max(np.abs(c.state_nodes[0]-expected)))
    residual=max(float(np.max(np.abs(rk4_numpy(c.state_nodes[k],u,c.node_times[k+1]-c.node_times[k],p)-c.state_nodes[k+1]))) for k,u in enumerate(c.controls))
    h=np.diff(sam.t); bh=c.body_heading
    fore,aft=longitudinal_extents(bh,p); lat=lateral_half_extent(bh,p)
    beta=np.arctan(p.lr/p.L*np.tan(c.delta))
    yaw=sam.v*np.cos(beta)*np.tan(c.delta)/p.L
    # Conservative rate envelope from endpoints; steering/speed monotonic per control segment.
    vmax=np.maximum(sam.v[:-1],sam.v[1:]); dmax=np.maximum(np.abs(c.delta[:-1]),np.abs(c.delta[1:]))
    yrmax=vmax*np.tan(dmax)/p.L
    turn=np.maximum(np.abs(bh[:-1]),np.abs(bh[1:]))+yrmax*h/2
    bmax=np.arctan(p.lr/p.L*np.tan(dmax))
    d_rate=vmax*np.minimum(1,np.sin(np.minimum(np.pi/2,turn+bmax)))
    s_lo=np.minimum(sam.s[:-1],sam.s[1:])-vmax*h/2
    s_hi=np.maximum(sam.s[:-1],sam.s[1:])+vmax*h/2
    d_lo=np.minimum(sam.d[:-1],sam.d[1:])-d_rate*h/2
    d_hi=np.maximum(sam.d[:-1],sam.d[1:])+d_rate*h/2
    body_rate=(max(p.lf+p.overhang_front,p.lr+p.overhang_rear)+p.width/2)*yrmax
    lat_hi=np.maximum(lat[:-1],lat[1:])+body_rate*h/2
    fore_hi=np.maximum(fore[:-1],fore[1:])+body_rate*h/2
    aft_hi=np.maximum(aft[:-1],aft[1:])+body_rate*h/2
    road_slack=min(float(np.min(road.d_left_edge-d_hi-lat_hi)),float(np.min(d_lo-lat_hi-road.right_edge_at(s_hi+fore_hi))))
    margins=np.asarray(profile.longitudinal_m); lateral=np.asarray(profile.lateral_m)
    req=np.maximum(margins[:-1],margins[1:]); latm=np.maximum(lateral[:-1],lateral[1:])
    if profile.knots is not None:
        kt,kl,kw=profile.knots
        for k,(a,b) in enumerate(zip(sam.t[:-1],sam.t[1:])):
            inside=(kt>=a)&(kt<=b)
            if np.any(inside): req[k]=max(req[k],float(np.max(kl[inside])));latm[k]=max(latm[k],float(np.max(kw[inside])))
    traces=[]; minimum=None; minimum_slack=None; interval_min=None; limit=None; checks=0; intervals=0; rejects=0
    for actor in traffic:
        lane=next(x for x in road.lanes if x.index==actor.lane_index)
        pos=actor.predict_s(sam.t); diff=pos-sam.s
        occupied=(sam.d+lat+lateral>=lane.d_center-lane.width/2)&(sam.d-lat-lateral<=lane.d_center+lane.width/2)
        clearance=np.where(diff>=0,diff-fore-actor.length_m/2,-diff-aft-actor.length_m/2)
        # Relative CoG motion enclosure, cancelling common forward translation.
        vmin=np.minimum(sam.v[:-1],sam.v[1:])
        rel_rate=np.maximum(np.abs(actor.v0_mps-vmax),np.abs(actor.v0_mps-vmin*np.cos(np.minimum(turn+bmax,np.pi/2))))
        dlo=np.minimum(diff[:-1],diff[1:])-rel_rate*h/2
        dhi=np.maximum(diff[:-1],diff[1:])+rel_rate*h/2
        lower=np.where(dlo>=0,dlo-fore_hi-actor.length_m/2,np.where(dhi<=0,-dhi-aft_hi-actor.length_m/2,-np.maximum(fore_hi,aft_hi)-actor.length_m/2))
        active=(d_hi+lat_hi+latm>=lane.d_center-lane.width/2)&(d_lo-lat_hi-latm<=lane.d_center+lane.width/2)
        if np.any(occupied):
            inds=np.flatnonzero(occupied);j=inds[np.argmin(clearance[inds]-margins[inds])]
            if minimum_slack is None or clearance[j]-margins[j]<minimum_slack:
                minimum_slack=float(clearance[j]-margins[j]);minimum=float(clearance[j]);limit=(actor.actor_id,float(sam.t[j]),actor.lane_index,float(margins[j]))
        if np.any(active):
            val=float(np.min(lower[active]-req[active]));interval_min=val if interval_min is None else min(interval_min,val)
        checks+=int(np.sum(occupied));intervals+=int(np.sum(active));rejects+=int(np.sum(active&(lower-req < 0.0)))
        traces.append(ActorCheckTrace(actor,pos,occupied,clearance,active,lower,dlo,dhi))
    violations={
        'dynamics_residual':residual,
        'terminal_lane':abs(float(sam.d[-1])-c.path.target_lane.d_center),
        'terminal_heading':abs(float(bh[-1])),
        'terminal_steering':abs(float(c.delta[-1])),
        'road':max(0.,-road_slack),
        'speed':max(0.,cfg.speed_floor_mps-float(np.min(sam.v)),float(np.max(sam.v))-p.v_max_abs,
                    cfg.speed_floor_mps-float(np.min(c.state_nodes[:,3])),float(np.max(c.state_nodes[:,3]))-p.v_max_abs),
        'heading':max(0.,float(np.max(np.abs(bh)))-.5,float(np.max(np.abs(c.state_nodes[:,2])))-.5),
        'initial_output_consistency':initial_output_residual,
        'steering':max(0.,float(np.max(np.abs(c.delta)))-p.delta_max),
        'steering_rate':max(0.,float(np.max(np.abs(c.controls[:,1])))-p.delta_rate_max),
        'acceleration':max(0.,float(np.max(c.controls[:,0]))-p.a_max,p.a_min-float(np.min(c.controls[:,0]))),
        'lateral_acceleration':max(0.,float(np.max(np.abs(sam.a_lat)))-p.a_lat_max),
        'friction':max(0.,float(np.max(np.hypot(sam.a_lon,sam.a_lat)))-p.mu*p.g),
        'traffic':max(0.,-(minimum_slack or 0.),-(interval_min or 0.))}
    if initial_requested_residual is not None:
        violations['initial_state']=initial_requested_residual
    finite=all(np.all(np.isfinite(z)) for z in (sam.s,sam.d,sam.v,bh,c.controls,c.state_nodes))
    ok=(finite and all(v<=tolerance for v in violations.values())
        and (minimum_slack is None or minimum_slack>=0.0)
        and (interval_min is None or interval_min>=0.0)
        and (minimum is None or minimum>0.0))
    return {'accepted':bool(ok),'violations':violations,'finite':finite,
            'initial_state_checked':expected is not None,
            'speed_floor_mps_checked':cfg.speed_floor_mps,'heading_limit_rad_checked':.5,'checked_samples':checks,
            'checked_intervals':intervals,'interval_rejections':rejects,'minimum_clearance_m':minimum,
            'minimum_slack_m':minimum_slack,'minimum_interval_slack_lower_bound_m':interval_min,
            'limiting':limit,'gap_audit':summarize_gap_checks(sam,traces,margins,req,lane_index=c.path.target_lane.index) if record and traffic else None}

class NlpSolveError(RuntimeError):
    def __init__(self,message,metadata):
        super().__init__(message);self.metadata=metadata


class NlpPlanner:
    """Retain previous primal trajectories for option-specific warm starts."""
    def __init__(self,config=None,params=REFERENCE_CAR):
        self.config=config or NlpConfig();self.params=params;self.previous={}

    def plan(self,road,s0,d0,v0,acc0,*,v_ref,grid=None,weights=None,params=None,
             dd0=0.,ddd0=0.,psi_rel0=None,traffic=(),margin_policy=None,
             record_gap_candidate_events=False,carry=None,dt=.02,**unused):
        p=params or self.params; cfg=self.config; grid=grid or CandidateGrid(); w=weights or CostWeights()
        values=[s0,d0,v0,acc0,v_ref,dd0,ddd0,dt]+([] if psi_rel0 is None else [psi_rel0])
        if not np.all(np.isfinite(values)) or dt<=0 or v0<0:
            raise ValueError('finite planner state and positive sampling dt required')
        traffic=tuple(traffic)
        if any(not isinstance(a,TrafficActor) for a in traffic): raise TypeError('traffic must contain TrafficActor values')
        if len({a.actor_id for a in traffic})!=len(traffic): raise ValueError('duplicate actor ids')
        if any(a.lane_index not in {q.index for q in road.lanes} for a in traffic): raise ValueError('actor lane not on road')
        if road.curve.max_abs_kappa>1e-12: raise ValueError('Arm D prototype supports straight roads only')
        policy=margin_policy or NoMargin(); start=time.perf_counter()
        here=min(road.lanes,key=lambda z:abs(z.d_center-d0))
        allowed=getattr(grid,'allowed_target_lane_indices',None)
        lanes=[x for x in road.lanes if abs(x.index-here.index)<=1 and x.exists_at(s0)
               and (allowed is None or x.index in allowed)]
        n=max(2,int(np.ceil(grid.horizon/cfg.node_dt))); h=grid.horizon/n;tn=np.linspace(0,grid.horizon,n+1)
        course=np.arctan(dd0); body=course if psi_rel0 is None else float(psi_rel0)
        beta=np.clip(course-body,-.25,.25)
        delta0=float(np.clip(np.arctan(p.L/p.lr*np.tan(beta)),-p.delta_max,p.delta_max))
        x0=np.array([s0,d0,body,v0,delta0])
        results=[];attempts=[];events=[]
        for lane in lanes:
            attempt={'target_lane_index':lane.index,'warm_start':lane.index in self.previous,'max_iter':cfg.max_iter,'max_cpu_time_s':cfg.max_cpu_time_s,'node_dt_s':h}
            try:
                sam,meta=self._solve(road,lane,x0,acc0,v_ref,tn,p,policy,w,carry,traffic)
                attempt.update(meta)
                prof=policy.profile(sam)
                verdict=validate_trajectory(sam,road,traffic,prof,p,cfg.residual_tolerance,record_gap_candidate_events,config=cfg,initial_state=x0)
                attempt['validation']= {k:v for k,v in verdict.items() if k!='gap_audit'}
                attempt['margin_out_of_support']=prof.out_of_support
                attempt['required_clearance_peak_m']=float(np.max(prof.longitudinal_m))
                attempt['lateral_margin_peak_m']=float(np.max(prof.lateral_m))
                if verdict['accepted']:
                    results.append((evaluate(sam,road,v_ref,p.a_lat_max,w),sam,prof,verdict,len(attempts)))
                    self.previous[lane.index]=sam
                if record_gap_candidate_events and traffic:
                    lim=verdict['limiting'];entry=candidate_target_lane_gap(sam,road,traffic,params=p)
                    events.append({'candidate_index':len(attempts),'candidate_index_basis':'nlp_terminal_option_order','target_lane_index':lane.index,'accepted':verdict['accepted'],'reason':'accepted' if verdict['accepted'] else 'nlp_independent_validation','checked_samples':verdict['checked_samples'],'checked_intervals':verdict['checked_intervals'],'minimum_slack_m':verdict['minimum_slack_m'],'minimum_interval_slack_lower_bound_m':verdict['minimum_interval_slack_lower_bound_m'],'predicted_entry_pair':entry,'checked_gaps':verdict['gap_audit'],'lane_change_candidate':lane!=here,'limiting_actor_id':lim[0] if lim else None,'limiting_time_s':lim[1] if lim else None})
            except (RuntimeError,ValueError) as exc:
                attempt.update(solver_success=False,error=str(exc)[-1000:])
                if isinstance(exc,NlpSolveError): attempt.update(exc.metadata)
            attempts.append(attempt)
        meta=dict(n_candidates=len(lanes),n_survivors=len(results),rejections={'nlp_failed_or_invalid':len(lanes)-len(results)},method='bicycle_nlp',work_units=0,nlp_attempts=tuple(attempts),nlp_total_wall_s=time.perf_counter()-start,margin_policy='D',margin_status=getattr(policy,'status','prototype_no_D_tracking_calibration'),margin_source=getattr(policy,'source','uncalibrated'),gap_candidate_events=tuple(events),gap_rejections=sum(a.get('validation',{}).get('violations',{}).get('traffic',0)>0 for a in attempts),gap_not_evaluated_count=sum('validation' not in a for a in attempts),interaction_work_units=sum(a.get('validation',{}).get('checked_samples',0) for a in attempts),interval_work_units=sum(a.get('validation',{}).get('checked_intervals',0) for a in attempts))
        meta['nlp_backend']=type(self).__name__
        meta.update({name:getattr(policy,attr,None) for name,attr in (
            ('margin_epsilon','epsilon'),('margin_budget_path','budget_path'),
            ('margin_budget_sha256','budget_sha256'),
            ('margin_prediction_budget_path','prediction_budget_path'),
            ('margin_prediction_budget_sha256','prediction_budget_sha256'),
            ('margin_coverage_scope','coverage_scope'),
            ('nlp_calibration_source_sha256','calibration_nlp_sha256'))})
        if not results:
            # Explicit conservative hold/decelerate fallback, never a grid-search winner.
            fallback=fallback_plan(road,s0,d0,v0,acc0,grid.horizon,dt)
            fallback_envelope=Envelope(p,road).check(fallback)
            fallback_profile=policy.profile(fallback)
            fallback_gap=check_candidate_clearance(
                fallback,road,traffic,required_clearance_m=fallback_profile.longitudinal_m,
                lateral_margin_m=fallback_profile.lateral_m,params=p,margin_knots=fallback_profile.knots,
            ) if traffic else None
            if fallback_gap is not None:
                meta['interaction_work_units']+=fallback_gap.checked_samples
                meta['interval_work_units']+=fallback_gap.checked_intervals
            return Plan(fallback,NlpDiagnostics(
                cost=None,fallback=True,nlp_status='all_options_failed_fallback',
                fallback_gap_safe=None if fallback_gap is None else fallback_gap.accepted,
                fallback_envelope_safe=fallback_envelope.feasible,
                fallback_envelope_binding=fallback_envelope.binding,
                traffic_emergency_required=fallback_gap is not None and not fallback_gap.accepted,
                selected_gap_candidate_index='fallback' if traffic else None,
                minimum_predicted_clearance_m=None if fallback_gap is None else fallback_gap.minimum_clearance_m,
                minimum_predicted_slack_m=None if fallback_gap is None else fallback_gap.minimum_slack_m,
                minimum_interval_slack_lower_bound_m=None if fallback_gap is None else fallback_gap.minimum_interval_slack_lower_bound_m,
                required_clearance_peak_m=float(np.max(fallback_profile.longitudinal_m)),
                lateral_margin_peak_m=float(np.max(fallback_profile.lateral_m)),
                margin_selected_out_of_support=fallback_profile.out_of_support,
                **meta))
        cost,sam,prof,verdict,index=min(results,key=lambda z:z[0].total)
        lim=verdict['limiting']
        return Plan(sam,NlpDiagnostics(cost=cost,fallback=False,nlp_status='independently_checked_prototype',selected_gap_candidate_index=index,minimum_predicted_clearance_m=verdict['minimum_clearance_m'],minimum_predicted_slack_m=verdict['minimum_slack_m'],minimum_interval_slack_lower_bound_m=verdict['minimum_interval_slack_lower_bound_m'],limiting_actor_id=lim[0] if lim else None,limiting_time_s=lim[1] if lim else None,limiting_lane_index=lim[2] if lim else None,required_clearance_peak_m=float(np.max(prof.longitudinal_m)),lateral_margin_peak_m=float(np.max(prof.lateral_m)),margin_selected_out_of_support=prof.out_of_support,**meta))

    def _solve(self,road,lane,x0,acc0,vref,tn,p,policy,w,carry,traffic):
        cfg=self.config;n=len(tn)-1;h=tn[1];op=ca.Opti();X=op.variable(5,n+1);U=op.variable(2,n)
        def f(x,u):
            beta=ca.atan(p.lr/p.L*ca.tan(x[4]))
            return ca.vertcat(x[3]*ca.cos(x[2]+beta),x[3]*ca.sin(x[2]+beta),x[3]*ca.cos(beta)*ca.tan(x[4])/p.L,u[0],u[1])
        def step(x,u):
            a=f(x,u);b=f(x+h*a/2,u);c=f(x+h*b/2,u);d=f(x+h*c,u)
            return x+h*(a+2*b+2*c+d)/6
        op.subject_to(X[:,0]==x0)
        op.subject_to(op.bounded(cfg.speed_floor_mps,X[3,:],p.v_max_abs))
        op.subject_to(op.bounded(-.5,X[2,:],.5))
        op.subject_to(op.bounded(-p.delta_max,X[4,:],p.delta_max))
        op.subject_to(op.bounded(p.a_min,U[0,:],p.a_max))
        op.subject_to(op.bounded(-p.delta_rate_max,U[1,:],p.delta_rate_max))
        # Smooth quintic initial guess is an optimiser seed, not a selected grid plan.
        z=tn/tn[-1]; shape=10*z**3-15*z**4+6*z**5
        guess=np.zeros((n+1,5));guess[:,0]=x0[0]+x0[3]*tn;guess[:,1]=x0[1]+(lane.d_center-x0[1])*shape;guess[:,3]=x0[3]
        if cfg.warm_start and lane.index in self.previous:
            prev=self.previous[lane.index];elapsed=max(0.,(x0[0]-prev.s[0])/max(x0[3],1.))
            for j,arr in enumerate((prev.s,prev.d,prev.candidate.body_heading,prev.v,prev.candidate.delta)):
                guess[:,j]=np.interp(tn+elapsed,prev.t,arr)
            guess[:,0]+=x0[0]-guess[0,0]
        guess[0]=x0;op.set_initial(X,guess.T)
        control_guess=np.zeros((n,2))
        if cfg.warm_start and lane.index in self.previous:
            prev=self.previous[lane.index];elapsed=max(0.,(x0[0]-prev.s[0])/max(x0[3],1.))
            for j in range(2): control_guess[:,j]=np.interp(tn[:-1]+elapsed,prev.candidate.node_times[:-1],prev.candidate.controls[:,j])
        op.set_initial(U,control_guess.T)
        seed_controls=np.zeros((n,2))
        seed_sample=_sample(guess,seed_controls,tn,road,lane,.02,p)
        seed_profile=policy.profile(seed_sample)
        lon=np.interp(tn,seed_sample.t,seed_profile.longitudinal_m)
        latm=np.interp(tn,seed_sample.t,seed_profile.lateral_m)
        obj=0
        for k in range(n):
            op.subject_to(X[:,k+1]==step(X[:,k],U[:,k]))
            beta=ca.atan(p.lr/p.L*ca.tan(X[4,k]))
            db=p.lr/p.L/(ca.cos(X[4,k])**2*(1+(p.lr/p.L*ca.tan(X[4,k]))**2))*U[1,k]
            alat=X[3,k]**2*ca.cos(beta)*ca.tan(X[4,k])/p.L+X[3,k]*db
            op.subject_to(op.bounded(-p.a_lat_max,alat,p.a_lat_max))
            op.subject_to(U[0,k]**2+alat**2 <= (p.mu*p.g)**2)
            # Same constant control acts up to the right endpoint; enforce both limits.
            for frac in (.5,1.):
                q=X[:,k]*(1-frac)+X[:,k+1]*frac
                be=ca.atan(p.lr/p.L*ca.tan(q[4]))
                br=p.lr/p.L/(ca.cos(q[4])**2*(1+(p.lr/p.L*ca.tan(q[4]))**2))*U[1,k]
                ay=q[3]**2*ca.cos(be)*ca.tan(q[4])/p.L+q[3]*br
                op.subject_to(op.bounded(-p.a_lat_max,ay,p.a_lat_max))
                op.subject_to(U[0,k]**2+ay**2 <= (p.mu*p.g)**2)
            jerk=(U[0,k]-(acc0 if k==0 else U[0,k-1]))/h
            obj+=h/tn[-1]*(w.time*((X[1,k]-lane.d_center)/road.lane_width)**2+w.comfort*(.03*jerk**2+.4*(alat/p.a_lat_max)**2+.05*U[1,k]**2))
        for k in range(n+1):
            psi=X[2,k];half=max(p.lf+p.overhang_front,p.lr+p.overhang_rear)*ca.fabs(ca.sin(psi))+p.width/2*ca.cos(psi)
            front=(p.lf+p.overhang_front)*ca.cos(psi)+p.width/2*ca.fabs(ca.sin(psi))
            edge=ca.if_else(X[0,k]+front>=road.drop_at,road.d_right_edge_through,-1.5*road.lane_width)
            pad=0 if k==0 else cfg.safety_padding_m
            op.subject_to(X[1,k]-half>=edge+pad);op.subject_to(X[1,k]+half<=road.d_left_edge-pad)
            aft=(p.lr+p.overhang_rear)*ca.cos(psi)+p.width/2*ca.fabs(ca.sin(psi))
            for actor in traffic:
                alane=next(q for q in road.lanes if q.index==actor.lane_index)
                apos=actor.s0_m+actor.v0_mps*tn[k]
                longitudinal=ca.fmax(apos-X[0,k]-front-actor.length_m/2,X[0,k]-apos-aft-actor.length_m/2)-float(lon[k])
                lateral=ca.fmax(X[1,k]-half-alane.d_center-alane.width/2,alane.d_center-alane.width/2-X[1,k]-half)-float(latm[k])
                op.subject_to(ca.fmax(longitudinal,lateral)>=pad)
        op.subject_to(X[1,-1]==lane.d_center);op.subject_to(X[2,-1]==0);op.subject_to(X[4,-1]==0)
        obj+=w.speed*((X[3,-1]-vref)/max(vref,1))**2
        if lane.is_dropping:obj+=w.merge*road.drop_at/ca.fmax(road.drop_at-X[0,-1],road.drop_at/20)
        op.minimize(obj)
        op.solver('ipopt',{'expand':True,'print_time':False},{'print_level':0,'max_iter':cfg.max_iter,'max_cpu_time':cfg.max_cpu_time_s,'tol':cfg.tolerance,'sb':'yes'})
        start=time.perf_counter()
        try:
            sol=op.solve()
        except RuntimeError as exc:
            try: stats=op.stats()
            except RuntimeError: stats={}
            raise NlpSolveError(str(exc),{'solver_success':False,'solver_status':stats.get('return_status','unknown_failure'),'iterations':stats.get('iter_count'),'solver_wall_s':time.perf_counter()-start}) from exc
        elapsed=time.perf_counter()-start
        nodes=np.array(sol.value(X)).T;controls=np.array(sol.value(U)).T
        sam=_sample(nodes,controls,tn,road,lane,.02,p)
        stats=sol.stats()
        return sam,{'solver_success':bool(stats['success']),'solver_status':stats['return_status'],'iterations':stats['iter_count'],'solver_wall_s':elapsed,'objective_surrogate':float(sol.value(obj))}
