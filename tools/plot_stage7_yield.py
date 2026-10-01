"""Stage7 controlled yielding figure, from retained raw traces only."""
from pathlib import Path
import argparse,json
import matplotlib
matplotlib.use('Agg')
import matplotlib.pyplot as plt

def main():
 p=argparse.ArgumentParser();p.add_argument('--input',required=True);p.add_argument('--ablation',required=True);p.add_argument('--output',required=True);a=p.parse_args()
 rows=[json.loads(x) for x in Path(a.input).read_text().splitlines()];first=rows[0]['settings'];rows=[r for r in rows if all(r['settings'].get(k)==v for k,v in first.items() if k!='mode')];ab=json.loads(Path(a.ablation).read_text());fig,axs=plt.subplots(2,3,figsize=(16,9));colors={'on':'#0072B2','off':'#D55E00','nonreactive':'#009E73'}
 for row in rows:
  name=row['settings']['mode'];f=row['trace']['ego_frames'];c=colors[name]
  axs[0,0].plot(f['s'],f['d'],label=f"{name}: {row['outcome']}",color=c)
  axs[0,2].plot(f['t'],f['vx'],label=name,color=c)
  axs[1,0].plot(f['t'],f['a'],label=name,color=c)
  axs[1,1].plot(f['t'],f['delta'],label=name,color=c)
 for d in (-3.5,0,3.5,7):axs[0,0].axhline(d,color='gray',lw=.4)
 axs[0,0].axvline(260,color='black',ls=':',label='Lane end');axs[0,0].set(xlabel='Road s [m]',ylabel='Lateral d [m]',title='Actual independent closed loops')
 for key,lab,color in [('on','ON','#0072B2'),('off','OFF, same ego','#D55E00'),('noego','No ego, same pose','#009E73')]:
  axs[0,1].plot([r['t'] for r in ab['series']],[r[key]['rear_clearance_m'] for r in ab['series']],label=lab,color=color)
 axs[0,1].axhline(4,color='black',ls='--',label='B nominal 4 m');axs[0,1].set(xlabel='Time [s]',ylabel='Rear bumper clearance [m]',title='Counterfactual at identical ON ego pose',xlim=(0,2.4))
 on=next(r for r in rows if r['settings']['mode']=='on');s=on['interaction'];events={'cue':s['interaction_cue_time_s'],'response':s['interaction_anticipatory_episodes'][0]['start_t_s'],'overlap':s['interaction_overlap_time_s'],'take':s['interaction_take_time_s']}
 for label,t in events.items():
  axs[0,1].axvline(t,color='gray',ls=':',lw=.7);axs[0,1].text(t,7.5,label,rotation=90,fontsize=8)
 axs[0,2].set(xlabel='Time [s]',ylabel='Ego longitudinal velocity [m/s]',title='Actual ego speed')
 axs[1,0].set(xlabel='Time [s]',ylabel='Applied acceleration [m/s2]',title='Actual longitudinal input')
 axs[1,1].set(xlabel='Time [s]',ylabel='Applied steer angle [rad]',title='Actual steering input')
 for key,color in [('on','#0072B2'),('off','#D55E00')]:
  checks=ab['same_ego_planner_checks'];axs[1,2].plot([x['t'] for x in checks],[x['comparisons'][key]['diagnostics']['n_survivors'] for x in checks],marker='o',label=key,color=color)
 axs[1,2].set(xlabel='Time [s]',ylabel='Feasible candidate count',title='Same ego state; observed traffic differs')
 for ax in axs.flat:ax.grid(alpha=.2);ax.legend(fontsize=7)
 family=('route + endpoint progress priority + 1.5s floor' if on['settings'].get('progress_priority') else 'optional deadline endpoint')
 latency=on.get('latency_model_status','unavailable')
 fig.suptitle('Constructed courtesy demo | unchanged 0.5 m/s2 rule | '+family+'\n'+latency+' | OFF/nonreactive stop at unresolved emergency: no safe-stop claim',fontsize=12)
 fig.tight_layout(rect=(0,0,1,.93));fig.savefig(a.output,dpi=160);plt.close(fig)
if __name__=='__main__':main()
