"""Publication candidates from previously derived evidence; no raw-log changes."""
from pathlib import Path
import numpy as np,pandas as pd
import matplotlib
matplotlib.use('Agg')
import matplotlib.pyplot as plt
from matplotlib import font_manager
from matplotlib.lines import Line2D
p=Path(__file__).resolve().parent;d=p/'data';e7=p/'Exp1-B';e4=p/'Exp2-A'
e7.mkdir(exist_ok=True);e4.mkdir(exist_ok=True)
font='Arimo' if any(f.name=='Arimo' for f in font_manager.fontManager.ttflist) else 'Liberation Sans'
plt.rcParams.update({'font.family':font,'pdf.fonttype':42,'ps.fonttype':42,'font.size':12,'axes.labelsize':12,'xtick.labelsize':11,'ytick.labelsize':11,'legend.fontsize':11,'savefig.bbox':'tight'})
def save(fig,ax,dest):
 ax.grid(axis='y',alpha=.24);ax.set_axisbelow(True);fig.tight_layout(pad=.7)
 for ext in ['pdf','png']:fig.savefig(dest.with_suffix('.'+ext),dpi=220)
 plt.close(fig)
g=pd.read_csv(d/'goal_events.csv');v=pd.read_csv(d/'trial_summary_full.csv')
assert len(g)==60 and len(v)==20 and (g.groupby(['condition','goal']).size()==10).all()
conds=['wifi','lora'];cols=['#305f78','#bc703c']
for metric,ylabel,tol,filename in [('position_error_m','Position error at goal result (m)',.25,'goal_position_error'),('abs_yaw_error_deg','Absolute yaw error at goal result (deg)',np.degrees(.25),'goal_yaw_error')]:
 fig,ax=plt.subplots(figsize=(6.35,3.8))
 for j,c in enumerate(conds):
  for k in [1,2,3]:
   y=g.loc[(g.condition==c)&(g.goal==k),metric].to_numpy();pos=k+(j-.5)*.32
   ax.boxplot(y,positions=[pos],widths=.25,patch_artist=True,showfliers=False,medianprops={'color':'#222222','linewidth':1.6},boxprops={'facecolor':cols[j],'alpha':.23,'edgecolor':cols[j]},whiskerprops={'color':cols[j]},capprops={'color':cols[j]})
   rng=np.random.default_rng(20261222+j*10+k)
   ax.scatter(pos+rng.uniform(-.075,.075,len(y)),y,s=16,color=cols[j],alpha=.78,edgecolors='none',zorder=3)
 ax.axhline(tol,color='#a63e3e',lw=1.5,ls='--')
 ax.set_xticks([1,2,3],['Goal 1','Goal 2','Goal 3']);ax.set_xlim(.55,3.45)
 ax.set_ylabel(ylabel);ax.set_ylim(0,max(g[metric].max(),tol)*1.25)
 proxies=[Line2D([0],[0],marker='o',ls='',color=c,label=l) for c,l in zip(cols,['Wi-Fi','LoRa'])]+[Line2D([0],[0],color='#a63e3e',ls='--',label=f'Configured Nav2 tolerance ({tol:.2f} '+('m)' if metric=='position_error_m' else 'deg)'))]
 ax.legend(handles=proxies,loc='upper center',frameon=False,ncol=2,fontsize=10)
 save(fig,ax,e7/filename)
g['position_within_reference']=g.position_error_m<=.25;g['yaw_within_reference']=g.abs_yaw_error_deg<=np.degrees(.25);g['both_within_reference']=g.position_within_reference&g.yaw_within_reference
g[['run','condition','goal','position_error_m','abs_yaw_error_deg','position_within_reference','yaw_within_reference','both_within_reference']].to_csv(e7/'tolerance_reference_evidence.csv',index=False)
g.groupby(['condition','goal'])[['position_within_reference','yaw_within_reference','both_within_reference']].agg(['count','sum']).to_csv(e7/'tolerance_reference_counts.csv')
rows=[]
for c in conds:
 a=v[v.condition==c];rows.append(dict(condition=c,n=len(a),completion_mean_s=a.completion_time_s.mean(),completion_sd_s=a.completion_time_s.std(),distance_mean_m=a.distance_m.mean(),distance_sd_m=a.distance_m.std()))
pd.DataFrame(rows).to_csv(e7/'trial_summary.csv',index=False)
# LaTeX tables using math mode for mean +/- sample SD.
def table(dest,headers,rows):
 n=len(headers); lines=[r'\begin{tabular}{l'+'r'*(n-1)+'}',r'\toprule',' & '.join(headers)+r' \\',r'\midrule']
 lines+=[' & '.join(map(str,row))+r' \\' for row in rows];lines += [r'\bottomrule',r'\end{tabular}'];dest.write_text('\n'.join(lines)+'\n')
def pm(m,s,digits):return '$'+format(m,f'.{digits}f')+r' \pm '+format(s,f'.{digits}f')+'$'
table(e7/'supplementary_trial_table.tex',['Communication','Trials','Completion time (s)','Travel distance (m)'],[[dict(wifi='Wi-Fi',lora='LoRa')[x['condition']],x['n'],pm(x['completion_mean_s'],x['completion_sd_s'],2),pm(x['distance_mean_m'],x['distance_sd_m'],3)] for x in rows])
B=[0,50,100,150,170];a=pd.read_csv(d/'stage1_run_inclusion_audit_348.csv');s=pd.read_csv(d/'stage1_duration_success_summary_6conditions.csv');ref=pd.read_csv(d/'distance_reference_check.csv');orig=pd.read_csv(d/'ch01_stage2_distance_trial_160.csv')
summary=[];tim=[];dis=[]
for b in B:
 c=f'LoRa_{b}B';z=s[s.condition==c].iloc[0];w=a[(a.condition==c)&(a.in_success_duration_stats==1)].total_duration_s_logged.to_numpy(dtype=float);assert len(w)==z.n_success_duration
 q=(orig[(orig.condition=='LoRa_0B')&(orig.primary_distance_inclusion==1)].distance_mid_m.to_numpy() if b==0 else ref.loc[ref.payload_B==b,'reference_distance_m'].to_numpy());assert len(q)==(80 if b==0 else 30)
 tim.append(w);dis.append(q)
 summary.append(dict(payload_B=b,attempts=int(z.analysis_cohort_n),successes=int(z.analysis_success_n),time_n=len(w),time_mean_s=w.mean(),time_sd_s=w.std(ddof=1),time_min_s=w.min(),time_max_s=w.max(),distance_n=len(q),distance_mean_m=q.mean(),distance_sd_m=q.std(ddof=1),distance_min_m=q.min(),distance_max_m=q.max()))
pd.DataFrame(summary).to_csv(e4/'old_cohort_summary.csv',index=False)
table(e4/'Table11_candidate.tex',['Payload (B)','Successful / attempts','Time $n$','Time (s)','Distance $n$','Distance (m)'],[[x['payload_B'],str(x['successes'])+'/'+str(x['attempts']),x['time_n'],pm(x['time_mean_s'],x['time_sd_s'],2),x['distance_n'],pm(x['distance_mean_m'],x['distance_sd_m'],3)] for x in summary])
for values,ylabel,name in [(tim,'Total completion time (s)','Figure10a_old_completion_time'),(dis,'Observed horizontal travel distance (m)','Figure10b_old_travel_distance')]:
 fig,ax=plt.subplots(figsize=(6.35,3.8));pos=np.arange(1,6)
 bp=ax.boxplot(values,positions=pos,widths=.46,patch_artist=True,showfliers=False,medianprops={'color':'#243847','lw':1.8})
 for box in bp['boxes']:box.set(facecolor='#d5e5ee',edgecolor='#556671',lw=1.1)
 for i,w in enumerate(values):ax.scatter(i+1+np.random.default_rng(20261024+i).uniform(-.14,.14,len(w)),w,s=12,alpha=.56,color='#447a97',edgecolors='none',zorder=3)
 ax.set_xticks(pos,[f'{b}\n(n={len(w)})' for b,w in zip(B,values)]);ax.set_xlabel('Additional payload (B)');ax.set_ylabel(ylabel);ax.set_xlim(.55,5.45);save(fig,ax,e4/name)
(e4/'Table10_candidate.tex').write_text((d/'Table10_candidate.tex').read_text())
