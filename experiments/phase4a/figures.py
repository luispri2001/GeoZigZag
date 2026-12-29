"""Regenerate eight figures from the derived tables alone."""
from pathlib import Path
import matplotlib
matplotlib.use('Agg')
import matplotlib.pyplot as plt
import numpy as np
import pandas as pd

HERE = Path(__file__).parent
BLUE, GREEN, RED, INK = '#2356a1','#007d71','#b54127','#182b42'
plt.rcParams.update({'font.size':10,'axes.spines.top':False,'axes.spines.right':False,
                     'axes.edgecolor':'#9baabb','text.color':INK,'axes.labelcolor':INK,
                     'axes.axisbelow':True,'svg.hashsalt':'p4a29','pdf.fonttype':42})


def panel(title,subtitle):
    fig,ax=plt.subplots(figsize=(8,4.7))
    fig.subplots_adjust(left=.17,right=.96,bottom=.17,top=.79)
    fig.text(.055,.91,title,fontsize=15,weight='bold')
    fig.text(.055,.84,subtitle,fontsize=9,color='#405772')
    ax.grid(axis='y',color='#dfe6ee',lw=.7)
    return fig,ax


def save(fig,name):
    out=HERE/'figures'
    out.mkdir(exist_ok=True)
    for ext in ('svg','png','pdf'):
        fig.savefig(out/(name+'.'+ext),dpi=185,bbox_inches='tight')
    svg=out/(name+'.svg')
    svg.write_text('\n'.join(line.rstrip() for line in svg.read_text().splitlines())+'\n')
    plt.close(fig)


def main():
    p,a,b,u,m,t=[pd.read_csv(HERE/'data'/(s+'.csv')) for s in
                 ('prefixes','ablations','bands','uncertainty_intervals','mission_sensitivity','pilot')]
    d=p[p.run.str.endswith('_auto11')]
    fig,ax=panel('D11  /  Lateral readiness precedes endpoint evidence',
                 'Archived auto11 prefixes  •  first lateral readiness at 14, first shared-end confirmation at 28')
    ax.plot(d.view,100*d.row_mae,color=BLUE,lw=2,label='Row MAE')
    ax.set(xlabel='Observations retained',ylabel='Transverse MAE (cm)')
    right=ax.twinx()
    right.plot(d.view,d.far_mae,color=RED,lw=2,label='Far-end MAE')
    right.set_ylabel('Individual far-end MAE (m)',color=RED)
    for k in (14,28):
        ax.axvline(k,color=GREEN,ls='--',lw=1)
    ax.legend(ax.lines[:1]+right.lines,['Transverse','Far end'],loc='upper right',frameon=False)
    save(fig,'01_convergence')
    fig,ax=panel('Estimated length during four surveys of one field',
                 'Seed 2111  •  circles mark first endpoint confirmation  •  dashed line marks nominal length')
    for suffix,col in zip(['adaptive11','repeat11','shifted11','auto11'],[BLUE,RED,GREEN,'#8051a8']):
        v=p[p.run.str.endswith('_'+suffix)]
        ax.plot(v.view,v.length,label=suffix,c=col,lw=1.8)
        row=v[v.confirmed==1].iloc[0]
        ax.scatter(row['view'],row.length,c=col,s=45,zorder=4)
    ax.axhline(18,ls='--',color=INK,lw=1)
    ax.set(xlabel='Observation index (one-based)',ylabel='Estimated length (m)')
    ax.legend(frameon=False,ncol=2,loc='lower right')
    save(fig,'02_length')
    fig,ax=panel('Fragility of 37 positive endpoint decisions',
                 'Number of sessions losing confirmation in at least one refit  •  repeated worlds included')
    z=a[a.run.isin(a.query('kind=="full" and confirmed==1').run)]
    names=['single','time3','time5','thin','perspective']
    vals=[z[z.kind==k].groupby('run').confirmed.min().eq(0).sum() for k in names]
    ax.bar_label(ax.bar(['One view','Block of 3','Block of 5','Thinning','Perspective'],vals,color=BLUE))
    ax.set(ylim=(0,42),ylabel='Sessions affected')
    save(fig,'03_fragility')
    fig,ax=panel('Perspective and low-band displacement',
                 'Median signed offset toward observer per session and optical-depth band  •  positive means nearer')
    groups=[b[b.bin_m==n].groupby('run').toward_camera_m.median().dropna()*1000 for n in (0,5,10)]
    for i,g in enumerate(groups):
        ax.scatter(i+np.linspace(-.16,.16,len(g)),g.sort_values(),s=16,color=BLUE,alpha=.72)
        ax.plot([i-.2,i+.2],[g.median()]*2,color=RED,lw=3)
    ax.axhline(0,color=INK,lw=.8)
    ax.set_xticks(range(3),[f'{k}–{k+5} m   (n={len(g)})' for k,g in zip((0,5,10),groups)])
    ax.set(xlim=(-.5,2.5),ylabel='Signed displacement (mm)',xlabel='Optical depth  •  red bars are medians across sessions')
    save(fig,'04_perspective')
    fig,ax=panel('Narrow view-bootstrap intervals miss row centers',
                 '87 row estimates from 24 historical surveys  •  points above the diagonal are outside the interval')
    v=u[u.method=='cluster_bootstrap']
    ax.scatter(v.width_m*500,v.error_m.abs()*1000,c=np.where(v.covered,GREEN,RED),s=26,alpha=.78)
    lim=max(v.width_m.max()*500,v.error_m.abs().max()*1000)*1.05
    ax.plot([0,lim],[0,lim],'--',color=INK,lw=1)
    ax.set(xlabel='Bootstrap half-width (mm)',ylabel='Absolute row error (mm)',xlim=(-1,lim),ylim=(-1,lim))
    save(fig,'05_error')
    fig,ax=panel('Historical coverage depends on the interval construction',
                 'Fraction of scored rows covered  •  leave-group-out maxima use a different target from 1.96 × scale')
    v=u[u.unit=='m'].groupby('method').covered.agg(['mean','sum','size']).sort_values('mean')
    labels=dict(operational_heuristic='Heuristic',cluster_bootstrap='Views',block_bootstrap_3='Blocks',
                cluster_regression='Regression',view_mad='MAD',heldout_world_max_q90='Scene q90',
                heldout_seed_max_q90='Seed q90')
    bars=ax.bar([labels[i] for i in v.index],v['mean']*100,color=[GREEN if 'heldout' in i else BLUE for i in v.index])
    ax.bar_label(bars,labels=[f'{i}/{j}' for i,j in zip(v['sum'],v['size'])],fontsize=9)
    ax.set(ylim=(0,110),ylabel='Row coverage (%)')
    ax.tick_params(axis='x',labelsize=8)
    save(fig,'06_coverage')
    fig,ax=panel('Geometric exposure of accepted GPS plans',
                 'Imposed perturbations  •  24 plans per factor, six scenes  •  0.30 m swept disk against finite stems')
    v=m[m.factor!='baseline'].groupby('factor').crop_intersections.apply(lambda x:(x>0).sum()).sort_values()
    ax.bar_label(ax.barh([i.rsplit('_',1)[0].replace('_',' ').title() for i in v.index],v,color=RED),padding=3)
    ax.set(xlim=(0,24),xlabel='Plans with at least one modeled intersection')
    save(fig,'07_mission')
    fig,ax=panel('Retrospective selection from recorded exterior views',
                 'Additional observations to first confirmation  •  five sequences, two fields  •  no motion cost')
    v=t[t.confirmed==1].groupby(['run','mode']).k.min().unstack()
    v=v[['chronological','novelty','cross','longitudinal','mission']]
    img=ax.imshow(v,cmap='Blues',vmin=0,vmax=16,aspect='auto')
    ax.grid(False)
    ax.set_xticks(range(5),['Chronology','Novelty','Transverse','Longitudinal','Mission proxy'])
    ax.set_yticks(range(5),[i.split('_')[-1] if 'D11' in i else 'D10b' for i in v.index])
    for (i,j),val in np.ndenumerate(v.values):
        ax.text(j,i,str(val),ha='center',va='center',color='white' if val>8 else INK,weight='bold')
    save(fig,'08_pilot')


if __name__=='__main__':
    main()
