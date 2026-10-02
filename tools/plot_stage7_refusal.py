from pathlib import Path
import argparse,json,math
import matplotlib
matplotlib.use('Agg')
import matplotlib.pyplot as plt
p=argparse.ArgumentParser();p.add_argument('--input',required=True);p.add_argument('--output',required=True);a=p.parse_args()
rows=[json.loads(x) for x in Path(a.input).read_text().splitlines()];r=next(x for x in rows if x['settings']['margin']==.5 and x['settings']['mode']=='off');f=r['trace']['ego_frames'];traffic=r['trace']['traffic_frames'];rear=[x for x in traffic if x['actor_id']=='target_rear'];fig,axes=plt.subplots(2,2,figsize=(12,8))
axes[0,0].plot(f['t'],f['s'],label='Ego');axes[0,0].plot([x['t'] for x in rear],[x['s_m'] for x in rear],label='Initially rear vehicle');axes[0,0].set(ylabel='Road s [m]',title='Let faster vehicle pass before merging')
axes[0,1].plot(f['t'],f['d']);axes[0,1].axhline(-1.75,color='gray',ls='--');axes[0,1].set(ylabel='Lateral d [m]',title='Observed lateral movement')
axes[1,0].plot(f['t'],[math.hypot(x,y) for x,y in zip(f['vx'],f['vy'])]);axes[1,0].axhline(5,color='gray',ls='--',label='Plant validity floor');axes[1,0].set(ylabel='Ego speed [m/s]',title='Deceleration remains above 5 m/s')
axes[1,1].plot(f['t'],f['a']);axes[1,1].set(ylabel='Applied acceleration [m/s2]',title='Actual longitudinal input')
for ax in axes.flat:ax.axvline(r['interaction']['interaction_take_time_s'],color='black',ls=':',label='Target-lane entry');ax.set_xlabel('Time [s]');ax.grid(alpha=.2);ax.legend(fontsize=8)
fig.suptitle('Courtesy OFF: B=0.5m, controlled faster-follower scene\nOne-sided gap after vehicle passes; not classified as negotiated finite gap');fig.tight_layout(rect=(0,0,1,.92));fig.savefig(a.output,dpi=160)
