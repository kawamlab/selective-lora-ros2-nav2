#!/usr/bin/env python3
"""E2 paper candidates, no changes to original analysis data."""
from pathlib import Path
import pandas as pd, numpy as np
import matplotlib
matplotlib.use('Agg')
import matplotlib.pyplot as plt
from matplotlib import font_manager
p=Path(__file__).resolve().parent
d=pd.read_csv(p/'E2_condition_summary.csv')
r=pd.read_csv(p/'E2_run_summary.csv')
assert len(d)==20 and len(r)==40 and d.attempts.sum()==10000
assert d.on_time.sum()==9999 and d.down_sent.sum()==d.down_received.sum()==9999
assert d.duplicate_down.sum()==1 and d.invalid_up.sum()==d.invalid_down.sum()==0
font='Arimo' if any(f.name=='Arimo' for f in font_manager.fontManager.ttflist) else 'Liberation Sans'
plt.rcParams.update({'font.family':font,'font.size':12,'axes.labelsize':12,'xtick.labelsize':11,'ytick.labelsize':11,'legend.fontsize':10,'pdf.fonttype':42,'ps.fonttype':42,'savefig.bbox':'tight'})
sty={'A':('#50545c','o','-','9600 bit/s, 200 ms'),'B':('#0072B2','s','--','57600 bit/s, 200 ms'),'C':('#D55E00','^','-.','9600 bit/s, 50 ms'),'D':('#009E73','D',':','57600 bit/s, 50 ms')}
for y,ry,label,ylim,file in [
 ('rtt_median_ms','median_rtt_ms','Median round-trip time (ms)',(0,650),'E2_rtt'),
 ('cycle_rate_hz','cycle_rate_hz','Deadline-completed exchange rate (Hz)',(0,7.1),'E2_cycle_rate')]:
 fig,ax=plt.subplots(figsize=(6.35,3.8))
 for k,(color,marker,ls,legend) in sty.items():
  a=d[d.condition==k].sort_values('added_bytes')
  ax.plot(a.added_bytes,a[y],label=legend,color=color,marker=marker,ms=5,mfc='white',ls=ls,lw=1.5)
  b=r[r.condition==k]
  ax.scatter(b.added_bytes,b[ry],color=color,marker=marker,alpha=.65,s=9,zorder=4)
 ax.set(xlabel='Additional uplink payload (B)',ylabel=label,xticks=[0,50,100,150,170],xlim=(-8,178),ylim=ylim)
 ax.grid(axis='y',alpha=.24);ax.set_axisbelow(True);ax.legend(loc='upper center',bbox_to_anchor=(.5,1.18),ncol=2,frameon=False)
 fig.tight_layout(pad=.75)
 for ext in ['pdf','png']:fig.savefig(p/f'{file}.{ext}',dpi=200)
 plt.close(fig)
# Exact counts and rounded descriptive quantities; no redundant goodput columns.
lines=[r'\begin{tabular}{rrrrrrrrrr}',r'\toprule',
r'UART & Check & Added & Uplink & Downlink & RTT & RTT & Exchange & RSSI up & RSSI down \\',
r'(bit/s) & (ms) & (B) & received & received & median (ms) & P95 (ms) & (Hz) & (dBm) & (dBm) \\',r'\midrule']
for i,a in enumerate(d.itertuples()):
 if i and i%5==0: lines.append(r'\midrule')
 lines.append(f'{a.baud} & {a.poll_s*1000:.0f} & {a.added_bytes} & {a.up_received}/{a.attempts} & {a.down_received}/{a.down_sent} & {a.rtt_median_ms:.0f} & {a.rtt_p95_ms:.0f} & {a.cycle_rate_hz:.2f} & {a.up_rssi_mean_dbm:.1f} & {a.down_rssi_mean_dbm:.1f} '+r'\\')
lines += [r'\bottomrule',r'\end{tabular}']
(p/'E2_communication_table.tex').write_text('\n'.join(lines)+'\n')
print('Finished; font:',font)
