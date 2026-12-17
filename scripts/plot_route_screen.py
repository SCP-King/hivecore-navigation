"""Plot paired counterfactuals from run_route_screen.py, without re-running a plant."""
import json
import sys
from pathlib import Path

import matplotlib
matplotlib.use("Agg")
import matplotlib.pyplot as plt
import numpy as np
from matplotlib.patches import Rectangle


def plot(source):
    data = json.loads(source.read_text())
    cfg = data["config"]
    colors = ["#087c76","#64738e","#cd5b29"]
    plt.rcParams.update({"font.family":["Noto Sans CJK SC","Noto Sans CJK JP","WenQuanYi Zen Hei"], "axes.unicode_minus":False,
                         "text.color":"#173752", "axes.labelcolor":"#173752",
                         "axes.edgecolor":"#becbd3", "xtick.color":"#40596b",
                         "ytick.color":"#40596b", "font.size":11})
    fig, axes = plt.subplots(2, 2, figsize=(12,7), gridspec_kw={"height_ratios":[1,1.6]})
    fig.suptitle("同一初态分别走左路和右路，哪条更快？", size=18, weight="bold")
    for col, name in enumerate(["S1","S2L"]):
        scene = next(s for s in cfg["scenes"] if s["id"] == name)
        offset = scene.get("offset_m",0.)
        length = cfg["bypass_length_m"]
        x = np.linspace(0,cfg["exit_x_m"],301)
        ax = axes[0,col]
        for sign, color in [(1,colors[0]),(-1,colors[2])]:
            y = (sign*cfg["amplitude_m"]+offset)*(1-np.cos(2*np.pi*np.minimum(x/length,1)))/2
            ax.plot(x,y,color=color,lw=2.5)
        ax.add_patch(Rectangle((length/2-.2,offset-.3),.4,.6,color="#233f5a"))
        ax.set_title(name+"    "+scene["label"]+"   ·   参考线",weight="bold")
        ax.set_aspect("equal")
        ax.set_ylim(-1.35,1.35)
        ax.set_ylabel("横向位置 (m)")
        ax = axes[1,col]
        base = np.arange(4)
        for j, label in enumerate(["左偏初态","居中初态","右偏初态"]):
            delta = [next(g for g in data["results"] if g["model"] == model
                          and g["scene"] == name and g["dt_s"] == cfg["dt_s"])["D_s"][j]
                     for model in cfg["models"]]
            ax.bar(base+.24*(j-1),delta,.22,color=colors[j],label=label,zorder=2)
        ax.set_xticks(base,["瞬时转向","预设响应","慢响应","低舵速"])
        ax.axhspan(-cfg["tie_s"],cfg["tie_s"],color="#e3eaf0")
        ax.axhline(0,color="#233f5a",lw=1)
        ax.set_ylim(-.12,.30)
        ax.set_ylabel("左路耗时 − 右路耗时 (s)")
        ax.grid(axis="y",color="#e4e9ec")
    fig.legend(*axes[1,0].get_legend_handles_labels(),loc="lower center",ncol=3,
               bbox_to_anchor=(.5,.048),frameon=False)
    fig.text(.5,.024,"负值为左路更快，正值为右路更快。灰带内按平局处理（±40 ms）。离线仿真，非实机数据。",ha="center")
    fig.tight_layout(rect=[0,.11,1,.97])
    fig.savefig(source.with_suffix(".png"),dpi=145)
    plt.close(fig)


if __name__ == "__main__":
    plot(Path(sys.argv[1]))
