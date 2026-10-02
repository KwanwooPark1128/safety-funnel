"""Independent 50Hz actual-motion audit; derivatives are sampled approximations."""
from pathlib import Path
import sys,json,argparse,hashlib
import numpy as np
ROOT=Path(__file__).resolve().parents[1];sys.path.insert(0,str(ROOT))
from src.model.params import REFERENCE_CAR
from src.model.frames import footprint_corners
from src.road import MergeRoad

def audit(row):
 f=row['trace']['ego_frames'];t=np.array(f['t'],dtype=float);p=REFERENCE_CAR;road=MergeRoad()
 result={'settings':row['settings'],'outcome':row['outcome'],'settling':row.get('settling'),'n_samples':len(t),'scope':'50Hz observed samples; acceleration/rate numerical finite differences, no continuous-time guarantee'}
 if len(t)<3:return {**result,'status':'NOT_EVALUATED_INSUFFICIENT_SAMPLES'}
 x={k:np.array(v,dtype=float) for k,v in f.items()}
 if np.any(np.diff(t)<=0) or any(a.shape!=t.shape or not np.all(np.isfinite(a)) for a in x.values()):raise ValueError('strict time and finite matching frame arrays required')
 speed=np.hypot(x['vx'],x['vy']);course=np.unwrap(x['psi']+np.arctan2(x['vy'],x['vx']))
 ax=np.gradient(x['vx'],t,edge_order=2)-x['r']*x['vy'];ay=np.gradient(x['vy'],t,edge_order=2)+x['r']*x['vx'];rate=np.gradient(x['delta'],t,edge_order=2)
 corners=footprint_corners(x['s'],x['d'],x['psi'],p)
 clear=np.minimum(road.d_left_edge-corners[:,:,1],corners[:,:,1]-road.right_edge_at(corners[:,:,0])).min(axis=1)
 # Also check each body-edge intersection with the lane-end discontinuity.
 for j in range(4):
  u=corners[:,j,:];v=corners[:,(j+1)%4,:];ds=v[:,0]-u[:,0]
  q=np.divide(road.drop_at-u[:,0],ds,out=np.full_like(ds,np.nan),where=np.abs(ds)>1e-12)
  selected=(q>=0)&(q<=1);d=u[:,1]+q*(v[:,1]-u[:,1]);clear[selected]=np.minimum(clear[selected],d[selected]-road.d_right_edge_through)
 kappa=np.gradient(course,t,edge_order=2)/speed
 measures={'abs_lateral_accel_mps2':np.abs(ay),'total_accel_mps2':np.hypot(ax,ay),'abs_steer_rad':np.abs(x['delta']),'abs_steer_rate_radps':np.abs(rate),'abs_path_curvature_per_m':np.abs(kappa),'speed_mps':speed,'longitudinal_accel_mps2':ax}
 upper={'abs_lateral_accel_mps2':p.a_lat_max,'total_accel_mps2':p.mu*p.g,'abs_steer_rad':p.delta_max,'abs_steer_rate_radps':p.delta_rate_max,'abs_path_curvature_per_m':p.kappa_max,'speed_mps':p.v_max_abs,'longitudinal_accel_mps2':p.a_max}
 rows={}
 for name,a in measures.items():
  bad=a>upper[name]+1e-8
  if name=='longitudinal_accel_mps2':bad|=a<p.a_min-1e-8
  if name=='speed_mps':bad|=a<5.-1e-8
  rows[name]={'minimum':float(a.min()),'maximum':float(a.max()),'upper_limit':upper[name],'violation_samples':int(bad.sum()),'first_violation_s':float(t[np.flatnonzero(bad)[0]]) if bad.any() else None}
 badroad=clear< -1e-8;rows['road_footprint_clearance_m']={'minimum':float(clear.min()),'violation_samples':int(badroad.sum()),'first_violation_s':float(t[np.flatnonzero(badroad)[0]]) if badroad.any() else None}
 failed=[k for k,v in rows.items() if v['violation_samples']]
 return {**result,'status':'OBSERVED_SAMPLED_PASS' if not failed else 'OBSERVED_SAMPLED_VIOLATION','failed_checks':failed,'metrics':rows,'collision_flag':row.get('collision'),'void_flag':row.get('void')}
if __name__=='__main__':
 p=argparse.ArgumentParser();p.add_argument('--input',required=True);p.add_argument('--output',required=True);a=p.parse_args();path=Path(a.input)
 result={'input_sha256':hashlib.sha256(path.read_bytes()).hexdigest(),'rows':[audit(json.loads(l)) for l in path.read_text().splitlines()]};Path(a.output).write_text(json.dumps(result,indent=2,allow_nan=False))
 print(json.dumps([(r['settings']['mode'],r['outcome'],r['status'],r.get('failed_checks')) for r in result['rows']]))
