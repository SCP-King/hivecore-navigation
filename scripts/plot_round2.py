"""Generate the research figure directly from the archived CSV outputs."""
import ast
from pathlib import Path
import sys

import matplotlib
matplotlib.use('Agg')
import matplotlib.pyplot as plt
from matplotlib.patches import Polygon, Rectangle
import numpy as np
import pandas as pd

ROOT=Path(__file__).resolve().parents[1]


def draw(folder,dest):
    import json
    cfg=json.loads((ROOT/'config/n01_latest_footprint.json').read_text())
    fixed=np.array(cfg['footprint_vertices_base_link_m'])
    packet=np.loadtxt(folder/'derived/ros_pop_packet.csv',delimiter=',')
    w=pd.read_csv(folder/'derived/ros_pop_world.csv')
    e=w.iloc[-1]
    c,s=np.cos(e.yaw),np.sin(e.yaw)
    plt.rcParams.update({'font.family':['Noto Sans CJK SC','Noto Sans CJK JP','WenQuanYi Zen Hei'],
                         'axes.unicode_minus':False,'text.color':'#1e344c','font.size':11,
                         'axes.spines.top':False,'axes.spines.right':False,'axes.edgecolor':'#aab8c4'})
    fig,axes=plt.subplots(2,2,figsize=(13,8),layout='constrained')
    fig.suptitle('仿真证据   /   绕障接触与左右路线排序',fontsize=19,weight='bold')
    teal,red,blue='#008778','#c44627','#3863a0'
    ax=axes[0,0]
    ax.add_patch(Rectangle((2.525,-.325),.55,.65,facecolor='#dee5ed',edgecolor='#4d617a'))
    ax.text(2.8,0,'托盘',ha='center')
    for poly,label,color in [(fixed,'仿真判碰轮廓',red),(packet,'轨迹包轮廓',teal)]:
        points=poly@np.array([[c,s],[-s,c]])+[e.x,e.y]
        ax.add_patch(Polygon(points,fill=False,edgecolor=color,lw=2,label=label))
    ax.plot(w.x.values,w.y.values,'--',color=blue,lw=1.4)
    ax.axis('equal')
    ax.set(xlim=(1.25,3.15),ylim=(-.48,1.06),xlabel='地图 x (m)',ylabel='地图 y (m)')
    ax.legend(loc='upper right',frameon=False)
    ax.set_title('A   首次接触时的两种车体轮廓',loc='left',weight='bold')
    ax=axes[0,1]
    for key,label,color in [('truth_poly','仿真判碰轮廓',red),('packet_gap','收到的轨迹包轮廓',teal)]:
        ax.plot(w.t.values-e.t,w[key].values*100,color=color,label=label,lw=2.2)
    ax.axhline(3,color='#516482',ls='--',label='3 cm 环境余量')
    ax.set(xlim=(-1.5,.03),ylim=(-1,36),xlabel='相对首次接触的时间 (s)',ylabel='至托盘净空 (cm)')
    ax.legend(frameon=False)
    ax.set_title('B   同一位姿重算净空，接触时相差 2.6 cm',loc='left',weight='bold')
    ax=axes[1,0]
    df=pd.read_csv(folder/'paired.csv')
    for i,(flag,color,label) in enumerate([(False,blue,'不减速'),(True,teal,'近似预对齐减速')]):
        a=df[df.taper==flag].set_index('scene').loc[['symmetric','narrow','s_curve']]
        xpos=np.arange(3)+(i-.5)*.33
        ax.bar(xpos,a.mean_ms.values,width=.31,color=color,label=label)
        ax.errorbar(xpos,a.mean_ms.values,yerr=[a.mean_ms-a.low_ms,a.high_ms-a.mean_ms],
                    color='#243b55',fmt='none',capsize=4)
        for x,y in zip(xpos,a.mean_ms):
            ax.text(x,y+9,'%g'%y,ha='center')
    ax.set_xticks(range(3),['对称','窄口','连续 S 弯'])
    ax.set(ylabel='反侧耗时 − 同侧耗时 (ms)',ylim=(0,221))
    ax.legend(ncol=2,frameon=False)
    ax.set_title('C   每场景 10 对种子，误差线为配对重采样区间',loc='left',weight='bold')
    ax=axes[1,1]
    df=pd.read_csv(folder/'ranking.csv')
    sub=df[(df.group=='interaction') & (df.rate==1.57) & (df.offset==.05) & df.taper]
    for row,color in zip(sub.itertuples(),[blue,teal,red]):
        ax.plot(range(3),ast.literal_eval(row.D_s),'o-',lw=2,color=color,label=f'{row.delay*1000:g} ms 延迟')
    ax.axhspan(-.04,.04,color='#dde6ee')
    ax.axhline(0,color='#496075',lw=.8)
    ax.set_xticks(range(3),['左弧切入','直行切入','右弧切入'])
    ax.set(ylabel='左路耗时 − 右路耗时 (s)',ylim=(-.38,1.16))
    ax.legend(ncol=3,frameon=False,fontsize=9)
    ax.set_title('D   障碍左偏 5 cm，减速开启，灰带内按平局',loc='left',weight='bold')
    fig.savefig(dest,dpi=155)
    plt.close(fig)


if __name__=='__main__':
    draw(Path(sys.argv[1]),ROOT/'docs/research/round2.png')
