"""Optional evidence plotter (requires matplotlib; not a model runtime dependency)."""
import json
import argparse
from pathlib import Path
import numpy as np
import matplotlib
matplotlib.use('Agg')
import matplotlib.pyplot as plt
parser=argparse.ArgumentParser(description=__doc__)
parser.add_argument('--evidence-root',type=Path,required=True)
r=parser.parse_args().evidence_root
a=json.loads((r/'stage7-c-tracking-calibration-20261001/report.json').read_text())
b=json.loads((r/'stage7-cv-calibration-v2-20261001/report.json').read_text())
rows=[json.loads(l) for l in (r/'stage7-c-tracking-calibration-20261001/validation.jsonl').read_text().splitlines()]
fig,ax=plt.subplots(1,3,figsize=(15,4.5),layout='constrained')
x=np.arange(7)+1
for variant,label in [('old_temporal','Old map'),('new_temporal','Residual calibrated')]:
 ax[0].plot(x,[100*z['observed_rate'] if 'observed_rate' in z else 100*z['rate'] for z in a['validation']['variants'][variant]['integer_times']['lateral']],marker='o',label=label)
ax[0].axhline(100*.05/3,color='black',linestyle='--',label='Per-source 1.667%')
ax[0].set(xlabel='Prediction time [s]',ylabel='Observed exceedance [%]',title='C lateral: pointwise (400 plans)');ax[0].legend(fontsize=8)
for variant,label in [('old','Old CV'),('new','New-recording calibration')]:
 ax[1].plot(x,np.array(b['validation'][variant]['pointwise_rate'])*100,marker='o',label=label)
ax[1].axhline(100*.05/3,color='black',linestyle='--')
ax[1].set(xlabel='Prediction time [s]',ylabel='Observed exceedance [%]',title='CV: 14,102 overlapping starts');ax[1].legend(fontsize=8)
rw=next(rw for rw in rows if rw['seed']==8814);tt=np.array(rw['t_s'])
ax[2].plot(tt,np.abs(rw['signed_temporal_lat_m']),label='Observed error')
ax[2].plot(tt,np.array(rw['base_lat_m'])+np.minimum(tt/.02,1)*a['correction_m'][1],label='New bound')
ax[2].set(xlabel='Time [s]',ylabel='Lateral error / bound [m]',title='Retained failure: seed 8814');ax[2].legend(fontsize=8)
for aa in ax:aa.grid(alpha=.2)
fig.suptitle('Synthetic tracking: no plan-release latency; CV: descriptive rates, no independence claim',fontsize=11)
fig.savefig(r/'stage7-c-margin-validation-20261001.png',dpi=160)
