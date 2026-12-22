"""Replot original selected cohorts without changing inclusion or values."""
from pathlib import Path
import numpy as np,pandas as pd
import matplotlib
matplotlib.use('Agg')
import matplotlib.pyplot as plt
p=Path(__file__).resolve().parent
data=pd.read_csv(p/'legacy_boxplot_values.csv')
plt.rcParams.update({'font.family':'Liberation Sans','font.size':12,'axes.labelsize':12,'xtick.labelsize':11,'ytick.labelsize':11,'pdf.fonttype':42,'savefig.bbox':'tight'})
for metric, label, name in [('total_duration_s','Total completion time (s)','Figure06'),('distance_mid_m','Cumulative horizontal travel distance (m)','Figure07')]:
 d=data if metric=='total_duration_s' else data[data.primary_distance_inclusion==1]
 fig,ax=plt.subplots(figsize=(6.2,3.8))
 for i,(cond,c) in enumerate([('Wi-Fi','#305f78'),('LoRa_0B','#bc703c')],1):
  y=d.loc[d.condition==cond,metric].to_numpy()
  ax.boxplot(y,positions=[i],widths=.50,patch_artist=True,showfliers=False,medianprops={'color':'#243847','linewidth':1.5},boxprops={'facecolor':c,'alpha':.22,'edgecolor':c},whiskerprops={'color':c},capprops={'color':c})
  rng=np.random.default_rng(20261222+i);ax.scatter(i+rng.uniform(-.17,.17,len(y)),y,s=13,color=c,alpha=.55,edgecolors='none',zorder=3)
 ax.set_xticks([1,2],[f'Wi-Fi\n(n={sum(d.condition=="Wi-Fi")})',f'LoRa 0 B\n(n={sum(d.condition=="LoRa_0B")})'])
 ax.set_xlim(.5,2.5);ax.set_ylabel(label);ax.grid(axis='y',alpha=.23);ax.set_axisbelow(True);fig.tight_layout(pad=.7)
 fig.savefig(p/(name+'.pdf'));plt.close(fig)
