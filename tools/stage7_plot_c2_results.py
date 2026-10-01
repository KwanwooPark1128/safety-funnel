"""Optional plot of C2 independent validation; requires matplotlib."""
import argparse,json
from pathlib import Path
import numpy as np
import matplotlib
matplotlib.use('Agg')
import matplotlib.pyplot as plt
p=argparse.ArgumentParser();p.add_argument('--evidence-root',type=Path,required=True);r=p.parse_args().evidence_root
report=json.loads((r/'stage7-c2-calibration-20261001/report.json').read_text())
row=report['variants']['new_temporal']['any_tracker_sample']
fig,ax=plt.subplots(figsize=(8,4.7),layout='constrained')
labels=['Longitudinal','Lateral'];vals=np.array([row[a]['rate']*100 for a in ('longitudinal','lateral')]);upper=np.array([row[a]['one_sided_95_upper']*100 for a in ('longitudinal','lateral')])
x=np.arange(2);ax.bar(x,vals,color=['#2D74B5','#268B72'],width=.5)
ax.errorbar(x,vals,yerr=[np.zeros(2),upper-vals],fmt='none',ecolor='black',capsize=8,label='One-sided 95% upper limit')
ax.axhline(100*.05/3,color='#B74B45',linestyle='--',label='Per-source target: 1.667%')
for i,axis in enumerate(('longitudinal','lateral')):
 ax.text(i,upper[i]+.16,f"{row[axis]['exceedances']}/400; upper {upper[i]:.3f}%",ha='center')
ax.set(xticks=x,xticklabels=labels,ylabel='Plans exceeding bound at any tracker sample [%]',ylim=(0,2.2),title='C2: fresh seeds 12000–12399, 400 plans')
ax.legend(loc='upper right',fontsize=8);ax.grid(axis='y',alpha=.2)
fig.supxlabel('Exact initial pose; no computation latency; 0.02 s samples; each endpoint separately.',fontsize=9)
fig.savefig(r/'stage7-c2-margin-validation-20261001.png',dpi=170)
