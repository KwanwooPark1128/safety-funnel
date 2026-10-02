"""Stock IPOPT with cached symbolic graphs; same constraints as nlp.py.

Only graph construction is cached. Every observed initial state, actor state,
margin vector and reference speed is updated on every call. Local IPOPT solves
and the independent base validator still run every cycle. No hard MPC deadline.
"""
from __future__ import annotations
import time
import numpy as np
import casadi as ca
from .nlp import NlpPlanner, NlpSolveError, _sample

class CachedNlpPlanner(NlpPlanner):
    def __init__(self,config=None,params=None):
        if params is None: super().__init__(config=config)
        else: super().__init__(config=config,params=params)
        self._graphs={}

    def _make_problem(self,road,lane,tn,p,w,traffic):
        cfg=self.config;n=len(tn)-1;h=tn[1]
        op=ca.Opti();X=op.variable(5,n+1);U=op.variable(2,n)
        P=op.parameter(7);lon=op.parameter(n+1);latm=op.parameter(n+1)
        actors=op.parameter(3,len(traffic)) if traffic else None
        def f(x,u):
            beta=ca.atan(p.lr/p.L*ca.tan(x[4]))
            return ca.vertcat(x[3]*ca.cos(x[2]+beta),x[3]*ca.sin(x[2]+beta),x[3]*ca.cos(beta)*ca.tan(x[4])/p.L,u[0],u[1])
        def step(x,u):
            a=f(x,u);b=f(x+h*a/2,u);c=f(x+h*b/2,u);d=f(x+h*c,u)
            return x+h*(a+2*b+2*c+d)/6
        op.subject_to(X[:,0]==P[:5])
        op.subject_to(op.bounded(cfg.speed_floor_mps,X[3,:],p.v_max_abs))
        op.subject_to(op.bounded(-.5,X[2,:],.5))
        op.subject_to(op.bounded(-p.delta_max,X[4,:],p.delta_max))
        op.subject_to(op.bounded(p.a_min,U[0,:],p.a_max))
        op.subject_to(op.bounded(-p.delta_rate_max,U[1,:],p.delta_rate_max))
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
            jerk=(U[0,k]-(P[5] if k==0 else U[0,k-1]))/h
            obj+=h/tn[-1]*(w.time*((X[1,k]-lane.d_center)/road.lane_width)**2+w.comfort*(.03*jerk**2+.4*(alat/p.a_lat_max)**2+.05*U[1,k]**2))
        for k in range(n+1):
            psi=X[2,k];half=max(p.lf+p.overhang_front,p.lr+p.overhang_rear)*ca.fabs(ca.sin(psi))+p.width/2*ca.cos(psi)
            front=(p.lf+p.overhang_front)*ca.cos(psi)+p.width/2*ca.fabs(ca.sin(psi))
            edge=ca.if_else(X[0,k]+front>=road.drop_at,road.d_right_edge_through,-1.5*road.lane_width)
            pad=0 if k==0 else cfg.safety_padding_m
            op.subject_to(X[1,k]-half>=edge+pad);op.subject_to(X[1,k]+half<=road.d_left_edge-pad)
            aft=(p.lr+p.overhang_rear)*ca.cos(psi)+p.width/2*ca.fabs(ca.sin(psi))
            for j,actor in enumerate(traffic):
                alane=next(q for q in road.lanes if q.index==actor.lane_index)
                apos=actors[0,j]+actors[1,j]*tn[k]
                longitudinal=ca.fmax(apos-X[0,k]-front-actors[2,j]/2,X[0,k]-apos-aft-actors[2,j]/2)-lon[k]
                lateral=ca.fmax(X[1,k]-half-alane.d_center-alane.width/2,alane.d_center-alane.width/2-X[1,k]-half)-latm[k]
                op.subject_to(ca.fmax(longitudinal,lateral)>=pad)
        op.subject_to(X[1,-1]==lane.d_center);op.subject_to(X[2,-1]==0);op.subject_to(X[4,-1]==0)
        obj+=w.speed*((X[3,-1]-P[6])/ca.fmax(P[6],1))**2
        if lane.is_dropping:obj+=w.merge*road.drop_at/ca.fmax(road.drop_at-X[0,-1],road.drop_at/20)
        op.minimize(obj)
        op.solver('ipopt',{'expand':True,'print_time':False},{'print_level':0,'max_iter':cfg.max_iter,'max_cpu_time':cfg.max_cpu_time_s,'tol':cfg.tolerance,'sb':'yes'})
        return op,X,U,P,lon,latm,actors,obj

    def _solve(self,road,lane,x0,acc0,vref,tn,p,policy,w,carry,traffic):
        cfg=self.config;n=len(tn)-1
        key=(cfg,p,w,n,float(tn[-1]),road.lane_width,road.drop_at,
             road.d_left_edge,lane,tuple(actor.lane_index for actor in traffic))
        reused=key in self._graphs
        before=time.perf_counter()
        if not reused: self._graphs[key]=self._make_problem(road,lane,tn,p,w,traffic)
        build_wall=time.perf_counter()-before
        op,X,U,P,lonp,latp,actorsp,obj=self._graphs[key]
        z=tn/tn[-1];shape=10*z**3-15*z**4+6*z**5
        guess=np.zeros((n+1,5));guess[:,0]=x0[0]+x0[3]*tn
        guess[:,1]=x0[1]+(lane.d_center-x0[1])*shape;guess[:,3]=x0[3]
        control_guess=np.zeros((n,2))
        if cfg.warm_start and lane.index in self.previous:
            prev=self.previous[lane.index];elapsed=max(0.,(x0[0]-prev.s[0])/max(x0[3],1.))
            for j,arr in enumerate((prev.s,prev.d,prev.candidate.body_heading,prev.v,prev.candidate.delta)):
                guess[:,j]=np.interp(tn+elapsed,prev.t,arr)
            guess[:,0]+=x0[0]-guess[0,0]
            for j in range(2):
                control_guess[:,j]=np.interp(tn[:-1]+elapsed,prev.candidate.node_times[:-1],prev.candidate.controls[:,j])
        guess[0]=x0
        seed_sample=_sample(guess,np.zeros((n,2)),tn,road,lane,.02,p)
        profile=policy.profile(seed_sample)
        op.set_value(P,np.r_[x0,acc0,vref])
        op.set_value(lonp,np.interp(tn,seed_sample.t,profile.longitudinal_m))
        op.set_value(latp,np.interp(tn,seed_sample.t,profile.lateral_m))
        if traffic:op.set_value(actorsp,np.array([[a.s0_m,a.v0_mps,a.length_m] for a in traffic]).T)
        op.set_initial(X,guess.T);op.set_initial(U,control_guess.T)
        # Explicitly clear dual initialization, matching a fresh stock IPOPT solve.
        op.set_initial(op.lam_g,0)
        start=time.perf_counter()
        extra={'nlp_graph_cache_reused':reused,'nlp_graph_build_wall_s':build_wall,
               'nlp_first_solver_call_includes_compilation':not reused,
               'nlp_graph_cache_size':len(self._graphs)}
        try:
            sol=op.solve()
        except RuntimeError as exc:
            try:stats=op.stats()
            except RuntimeError:stats={}
            raise NlpSolveError(str(exc),{'solver_success':False,'solver_status':stats.get('return_status','unknown_failure'),'iterations':stats.get('iter_count'),'solver_wall_s':time.perf_counter()-start,**extra}) from exc
        wall=time.perf_counter()-start
        nodes=np.array(sol.value(X)).T;controls=np.array(sol.value(U)).T
        sam=_sample(nodes,controls,tn,road,lane,.02,p);stats=sol.stats()
        return sam,{'solver_success':bool(stats['success']),'solver_status':stats['return_status'],
                    'iterations':stats['iter_count'],'solver_wall_s':wall,
                    'objective_surrogate':float(sol.value(obj)),**extra}
