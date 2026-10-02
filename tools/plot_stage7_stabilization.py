"""Compare retained failed route/progress policies with selected stable demo."""
from pathlib import Path
import json,argparse
import numpy as np
import matplotlib
matplotlib.use('Agg')
import matplotlib.pyplot as plt
p=argparse.ArgumentParser();p.add_argument('--evidence',required=True);a=p.parse_args();base=Path(a.evidence)
items=[('stage7-yield-route-representatives-v15.jsonl','Route only (+40m stop)','#777777'),('stage7-yield-progress-v20-trace.jsonl','Progress, no floor (+100m)','#D55E00'),('stage7-yield-stable-triplet-v22.jsonl','Progress, 1.5s floor (+100m)','#0072B2')]
fig,axs=plt.subplots(3,2,figsize=(14,11))
for file,label,color in items:
 r=json.loads((base/file).read_text().splitlines()[0]);f={k:np.asarray(v) for k,v in r['trace']['ego_frames'].items()};t=f['t'];course=f['psi']+np.arctan2(f['vy'],f['vx']);ay=np.gradient(f['vy'],t,edge_order=2)+f['r']*f['vx']
 axs[0,0].plot(t,f['d'],label=label,color=color);axs[0,1].plot(t,course,label=label,color=color)
 axs[1,0].plot(t,f['delta'],label=label,color=color)
 plans=[q for q in r['trace']['plans'] if q.get('selected_path_s_complete_m') is not None]
 if plans:axs[1,1].plot([q['t_obs'] for q in plans],[q['selected_path_s_complete_m']-float(np.interp(q['t_obs'],t,f['s'])) for q in plans],label=label,color=color)
 axs[2,0].plot(t,ay,label=label,color=color);axs[2,1].plot([q['t_obs'] for q in r['trace']['plans']],[q['n_survivors'] for q in r['trace']['plans']],label=label,color=color)
for ax,limit in [(axs[0,0],.3),(axs[0,1],.03)]:ax.axhspan(-limit,limit,color='green',alpha=.12);ax.axvspan(4.36,8.34,color='green',alpha=.06)
axs[0,0].set(ylabel='Lateral d [m]',title='Lane0 target and +/-0.3m gate');axs[0,1].set(ylabel='Course [rad]',title='Actual heading + sideslip and +/-0.03rad gate')
axs[1,0].set(ylabel='Applied steer [rad]',title='Actual steering');axs[1,1].set(ylabel='Selected endpoint - observed s [m]',title='Remaining path length (only final metadata retained)')
axs[2,0].set(ylabel='Approx. lateral acceleration [m/s2]',title='d(vy)/dt + r*vx at 50Hz');axs[2,0].axhline(3.924,color='black',ls='--');axs[2,0].axhline(-3.924,color='black',ls='--')
axs[2,1].set(ylabel='Feasible candidate count',title='All feasibility checks precede selection')
for ax in axs.flat:ax.set_xlabel('Time [s]');ax.grid(alpha=.2);ax.legend(fontsize=8)
fig.suptitle('Failed versions retained; selected B demo stable for 3.98s (4.36-8.34s)\n1.5s floor chosen after three design candidates; sampled evidence only',fontsize=13);fig.tight_layout(rect=(0,0,1,.94));fig.savefig(base/'stage7-yield-stabilization-v22.png',dpi=160)
