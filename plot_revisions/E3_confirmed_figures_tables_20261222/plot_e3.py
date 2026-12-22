from pathlib import Path
import numpy as np,pandas as pd,matplotlib as mpl
mpl.use('Agg')
import matplotlib.pyplot as plt
from matplotlib import font_manager
ROOT=Path(__file__).resolve().parent;OUT=ROOT/'figures';OUT.mkdir(exist_ok=True)
fonts={f.name for f in font_manager.fontManager.ttflist}
mpl.rcParams.update({'font.family':'Arimo' if 'Arimo' in fonts else 'Liberation Sans','pdf.fonttype':42,'ps.fonttype':42,'font.size':12,'axes.labelsize':12,'xtick.labelsize':11,'ytick.labelsize':11,'legend.fontsize':11,'savefig.bbox':'tight','figure.facecolor':'white','axes.facecolor':'white'})
r=pd.read_csv(ROOT/'trial_metrics.csv');a=pd.read_csv(ROOT/'anchor_metrics.csv')
def save(fig,n):
 fig.tight_layout(pad=.6);fig.savefig(OUT/(n+'.pdf'),pad_inches=.07);fig.savefig(OUT/(n+'.png'),dpi=220,pad_inches=.07);plt.close(fig)
def plot(mode,metric,ylabel,n,offset=0,scale=1,labels=('At Goal Result','Final 1 s'),ref=True):
 pref='E3_L' if mode=='linear' else 'E3_R'; other='K_v' if mode=='rotation' else 'K_\\omega'
 ordered=[pref+str(i).zfill(2) for i in [3,2,4,5,1]]
 gains=['0.90','1.00','1.02' if mode=='linear' else '1.01','1.10','Original']
 fig,ax=plt.subplots(figsize=(6.35,3.8))
 for j,(col,lab,color,m) in enumerate(zip(metric,labels,['#2a7596','#b87643'],['o','s'])):
  for i,block in enumerate(ordered):
   v=(r.loc[r.block.eq(block),col].to_numpy()+offset)*scale
   x=i+(-.14 if j==0 else .14);jit=np.linspace(-.07,.07,len(v))
   ax.scatter(x+jit,v,s=15,alpha=.45,c=color,marker=m,zorder=3)
   ax.errorbar(x,v.mean(),yerr=v.std(ddof=1),fmt=m,c=color,capsize=3,lw=1.3,ms=6,zorder=4,label=lab if i==0 else None)
 ax.axhline(0,color='#707070',ls='--',lw=.8);ax.axvline(3.5,color='#bbbbbb',ls=':',lw=.8)
 ax.set_xticks(range(5),gains);ax.set_xlabel(r'Linear Gain $K_v$' if mode=='linear' else r'Angular Gain $K_\omega$');ax.set_ylabel(ylabel);ax.grid(axis='y',alpha=.24);ax.legend(frameon=False,loc='best')
 save(fig,n)
plot('linear',['result_forward_m','final_forward_m'],'Signed Forward Displacement Error (cm)','A1_linear_motion',offset=-1,scale=100)
plot('rotation',['result_rel_yaw_deg','final_rel_yaw_deg'],'Signed Rotation Error (deg)','A2_rotation_motion',offset=-90)
plot('linear',['actual_anchor_long_bias_m','anchor_long_bias_m'],'Mean Signed Longitudinal Residual (mm)','B1_linear_residual',scale=1000,labels=('Actual Overwrite','Virtual Prediction'))
plot('rotation',['actual_anchor_yaw_bias_deg','anchor_yaw_bias_deg'],'Mean Signed Angular Residual (deg)','B2_rotation_residual',labels=('Actual Overwrite','Virtual Prediction'))
# interval bins entirely within goal window, pool event-level descriptive (counts/trials reported).
b=a[a.within_goal_window].copy()
b['interval_group']=pd.cut(b.interval_s,[0,.25,.45,.65,1,2,np.inf])
rows=[]
for (mode,interval),g in b.groupby(['mode','interval_group'],observed=True):
 rows.append(dict(mode=mode,interval=str(interval),n_anchors=len(g),n_trials=g.trial_id.nunique(),actual_xy_rmse_m=np.sqrt(np.mean(g.actual_xy_m**2)),virtual_xy_rmse_m=np.sqrt(np.mean(g.virtual_xy_m**2)),actual_yaw_rmse_deg=np.degrees(np.sqrt(np.mean(g.actual_yaw_rad**2))),virtual_yaw_rmse_deg=np.degrees(np.sqrt(np.mean(g.virtual_yaw_rad**2)))))
pd.DataFrame(rows).to_csv(ROOT/'interval_residual_summary.csv',index=False)
