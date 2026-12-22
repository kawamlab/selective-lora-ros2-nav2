"""Trial figures following Step 4-F generate_figures.py visual settings."""
from pathlib import Path
import numpy as np
import pandas as pd
import matplotlib as mpl
mpl.use('Agg')
import matplotlib.pyplot as plt
from matplotlib import font_manager
ROOT=Path(__file__).resolve().parents[1];OUT=ROOT/'figures';OUT.mkdir(exist_ok=True)
fonts={f.name for f in font_manager.fontManager.ttflist}; FONT='Arimo' if 'Arimo' in fonts else 'Liberation Sans'
mpl.rcParams.update({'font.family':FONT,'pdf.fonttype':42,'ps.fonttype':42,'font.size':12,'axes.labelsize':12,'xtick.labelsize':11,'ytick.labelsize':11,'legend.fontsize':11,'savefig.bbox':'tight','figure.facecolor':'white','axes.facecolor':'white'})
S=pd.read_csv(ROOT/'results/primary_by_site.csv');R=pd.read_csv(ROOT/'results/run_metrics.csv')
B=pd.read_csv(ROOT/'results/blocks_50.csv');P=pd.read_csv(ROOT/'results/packets.csv')
# Outer open marker makes the two 10 m results visible without displacing distances.
STYLES=[('Outdoor-to-outdoor','#2a7596','o',52,False),('Indoor-to-outdoor','#b87643','s',52,False),('Indoor-to-indoor','#45576d','D',108,True)]
def base(ax):
 ax.grid(axis='y',alpha=.24);ax.set_axisbelow(True);ax.set_xlim(-5,315);ax.set_xticks([0,50,100,150,200,250,300]);ax.set_xlabel('Communication Distance (m)')
def draw(ax,key,label,lim=None,reference=False):
 for env,col,marker,size,open_ in STYLES:
  q=S[S.environment.eq(env)&S[key].notna()]
  ax.scatter(q.distance_m,q[key],s=size,marker=marker,facecolors='none' if open_ else col,edgecolors=col,linewidths=1.4 if open_ else .7,label=env,zorder=5 if open_ else 4)
 if reference:
  q=R[~R.primary];ax.scatter(q.distance_m,q.success_percent,s=50,color='#888888',marker='x',linewidths=1.35,zorder=3,label='Manually Stopped Run (Reference)')
 if key=='up_rssi_dbm_mean':
  for env,col,*_ in STYLES:
   q=S[S.environment.eq(env)&S[key].notna()]
   ax.errorbar(q.distance_m,q[key],yerr=q.up_rssi_dbm_sd,fmt='none',ecolor=col,alpha=.85,capsize=3,lw=1,zorder=2)
 ax.set_ylabel(label)
 if lim:ax.set_ylim(*lim)
 base(ax)
def save(fig,name):
 fig.savefig(OUT/(name+'.pdf'),pad_inches=.07);fig.savefig(OUT/(name+'.png'),dpi=220,pad_inches=.07);plt.close(fig)
metrics=[('success_percent','Round-trip Success Rate (%)',(-5,105),True,'A1_success_rate'),('up_rssi_dbm_mean','Uplink RSSI (dBm)',(-115,-40),False,'A2_uplink_rssi'),('exchange_hz','Effective Round-trip Rate (Hz)',(-.25,5.35),False,'A3_exchange_rate')]
for key,label,lim,ref,name in metrics:
 fig,ax=plt.subplots(figsize=(6.35,3.8));draw(ax,key,label,lim,ref)
 ax.legend(frameon=False,loc='best');fig.tight_layout(pad=.7);save(fig,name)
fig,axs=plt.subplots(3,1,figsize=(6.35,8.3))
for i,(key,label,lim,ref,name) in enumerate(metrics):
 draw(axs[i],key,label,lim,ref);axs[i].set_title(f'({chr(97+i)})',loc='left',fontsize=12,fontweight='bold',pad=3)
# figure-level common legend includes reference from the first panel only
handles,labels=axs[0].get_legend_handles_labels();fig.legend(handles,labels,loc='upper center',ncol=2,frameon=False,bbox_to_anchor=(.5,.995))
fig.tight_layout(rect=(0,0,1,.90),pad=.8);save(fig,'A_combined')
# Equal-count sensitivity (not a time series).
fig,ax=plt.subplots(figsize=(6.35,3.8))
for d,col,mark in [(200,'#2a7596','o'),(300,'#b87643','s')]:
 b=B[(B.environment=='Outdoor-to-outdoor')&(B.distance_m==d)]
 ax.plot(b.attempt_end,b.success_percent,marker=mark,ms=4.5,lw=1.25,color=col,label=f'{d} m')
ax.set(xlabel='Cumulative Communication Attempts',ylabel='Success Rate per 50 Attempts (%)',ylim=(-5,105),xlim=(0,1030))
ax.axhline(20,color='#888888',ls='--',lw=1,label='Early-stop Threshold');ax.grid(axis='y',alpha=.24);ax.legend(frameon=False,loc='center right');fig.tight_layout(pad=.7);save(fig,'B1_block_diagnostic')
# True elapsed observation: time since previous successful response; terminal gaps retained.
fig,axs=plt.subplots(2,1,figsize=(6.35,5.25),sharex=True)
for ax,d,col in zip(axs,[200,300],['#2a7596','#b87643']):
 a=P[(P.environment=='Outdoor-to-outdoor')&(P.distance_m==d)&P.primary]
 r=R[(R.environment=='Outdoor-to-outdoor')&(R.distance_m==d)&R.primary].iloc[0]
 first=a.up_tx_ns.iloc[0];t=(a.loc[a.on_time,'down_rx_ns'].to_numpy(dtype=float)-first)/1e9
 # Construct age ramp from previous success. At study start age based on first send, not prior updates.
 x=[0];y=[0];prev=0
 for v in t:x.extend([v,v]);y.extend([v-prev,0]);prev=v
 x.append(r.active_s);y.append(r.active_s-prev)
 ax.plot(x,y,lw=1,color=col);ax.set_ylabel('Time Since Last\nSuccess (s)');ax.grid(axis='y',alpha=.24);ax.text(.985 if d==200 else .025,.93,f'{d} m',ha='right' if d==200 else 'left',va='top',transform=ax.transAxes)
 ax.axvline(r.active_s,color=col,ls=':',lw=1);ax.set_ylim(bottom=0)
axs[-1].set_xlabel('Elapsed Test Time (s)');fig.tight_layout(pad=.75);save(fig,'B2_elapsed_gap_diagnostic')
print('Font:',FONT)
