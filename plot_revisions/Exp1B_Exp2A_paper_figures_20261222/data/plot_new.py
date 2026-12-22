import sys
from pathlib import Path
import numpy as np,pandas as pd
import matplotlib
matplotlib.use('Agg')
import matplotlib.pyplot as plt
from matplotlib import font_manager
p=Path(sys.argv[1])
font='Arimo' if any(f.name=='Arimo' for f in font_manager.fontManager.ttflist) else 'Liberation Sans'
plt.rcParams.update({'font.family':font,'pdf.fonttype':42,'ps.fonttype':42,'font.size':12,'axes.labelsize':12,'xtick.labelsize':11,'ytick.labelsize':11,'legend.fontsize':11,'savefig.bbox':'tight'})
a=pd.read_csv(p/'run_audit.csv');v=pd.read_csv(p/'intervals.csv');s=pd.read_csv(p/'condition_summary.csv');B=[0,50,100,150,170]
def save(f,name):
    f.tight_layout(pad=.75)
    for ext in ['pdf','png']:f.savefig(p/(name+'.'+ext),dpi=220)
    plt.close(f)
arr=[v[v.payload_B==b].interval_s.values for b in B]
# Full ECDF, log x reveals both dominant intervals and long tail, retains all data.
f,ax=plt.subplots(figsize=(6.35,3.8))
for b,d,c,ls in zip(B,arr,['#2a7596','#b87643','#52855e','#786392','#333333'],['-','--','-.',':','-']):
    x=np.sort(d);ax.step(x,np.arange(1,len(x)+1)/len(x)*100,where='post',label=f'{b} B',color=c,linestyle=ls,lw=1.5)
ax.axvline(1,color='#777777',lw=.8,ls='--');ax.set_xscale('log');ax.set_xticks([.1,.2,.4,.6,1,2,5],['0.1','0.2','0.4','0.6','1','2','5']);ax.set_xlim(min(.1,min(map(min,arr))*.9),max(map(max,arr))*1.12);ax.set_ylim(0,101);ax.set_xlabel('Interval between recorded robot-state updates (s)');ax.set_ylabel('Cumulative proportion (%)');ax.legend(frameon=False,loc='lower right');ax.grid(alpha=.24);ax.set_axisbelow(True);save(f,'Figure09_ecdf_candidate')
# Complementary ECDF, for visualizing the tail (strict >; zero retained on linear y axis)
f,ax=plt.subplots(figsize=(6.35,3.8))
for b,d,c,ls in zip(B,arr,['#2a7596','#b87643','#52855e','#786392','#333333'],['-','--','-.',':','-']):
    x=np.unique(np.r_[.9,d[d>.9],5]);y=100*np.array([(d>t).mean() for t in x]);ax.step(x,y,where='post',label=f'{b} B',color=c,linestyle=ls,lw=1.5)
ax.axvline(1,color='#777777',lw=.8,ls='--');ax.set_xlim(.9,5);ax.set_ylim(0,.85);ax.set_xlabel('Interval threshold (s)');ax.set_ylabel('Proportion exceeding threshold (%)');ax.legend(frameon=False);ax.grid(alpha=.24);save(f,'Figure09_tail_candidate')
# alternative full box plot, fliers explicitly visible
f,ax=plt.subplots(figsize=(6.35,3.8));pos=np.arange(1,6)
bp=ax.boxplot(arr,positions=pos,widths=.46,patch_artist=True,showfliers=True,medianprops={'color':'#243847','lw':1.8},flierprops={'marker':'.','markersize':2,'markeredgecolor':'#447a97','alpha':.4})
for box in bp['boxes']:box.set(facecolor='#d5e5ee',edgecolor='#556671',lw=1.1)
ax.set_xticks(pos,[str(b) for b in B]);ax.set_xlabel('Additional payload (B)');ax.set_ylabel('Interval between recorded robot-state updates (s)');ax.grid(axis='y',alpha=.24);ax.set_axisbelow(True);save(f,'Figure09_boxplot_candidate')
f,ax=plt.subplots(figsize=(6.35,3.8));arr=[a[(a.payload_B==b)&a.include].duration_s.values for b in B]
bp=ax.boxplot(arr,positions=pos,widths=.46,patch_artist=True,showfliers=False,medianprops={'color':'#243847','lw':1.8})
for box in bp['boxes']:box.set(facecolor='#d5e5ee',edgecolor='#556671',lw=1.1)
for j,d in enumerate(arr):
    rng=np.random.default_rng(20261024+j);ax.scatter(j+1+rng.uniform(-.14,.14,len(d)),d,s=12,alpha=.56,color='#447a97',edgecolors='none',zorder=3)
ax.set_xticks(pos,[f'{b}\n(n={len(d)})' for b,d in zip(B,arr)]);ax.set_ylabel('Total completion time (s)');ax.set_xlabel('Additional payload (B)');ax.set_ylim(20,50);ax.set_xlim(.55,5.45);ax.grid(axis='y',alpha=.24);ax.set_axisbelow(True);save(f,'Figure10_duration_candidate')
# table source, one consistent aggregation
r=[r'\begin{tabular}{rrrrrrrr}',r'\toprule',r'Additional payload (B) & Runs & Intervals & Median (s) & 95th pct. (s) & Max. (s) & $>1$ s & (\%) \\',r'\midrule']
for x in s.itertuples():r.append(f'{x.payload_B} & {x.successful_runs} & {x.intervals} & {x.median_s:.2f} & {x.p95_s:.2f} & {x.max_s:.2f} & {x.gt1_n} & {x.gt1_pct:.2f} '+r'\\')
r += [r'\bottomrule',r'\end{tabular}']
(p/'Table10_candidate.tex').write_text('\n'.join(r)+'\n')
