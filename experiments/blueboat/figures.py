"""Generate the three comparison figures from archived trajectories and their metrics."""
import numpy as np
import matplotlib
matplotlib.use("Agg")
import matplotlib.pyplot as plt
from matplotlib.lines import Line2D

NAMES = ["PD", "IOFL"]
COLORS = {"PD":"#68428b", "IOFL":"#007468"}


def key(name, style="-"):
    return Line2D([], [], color=COLORS.get(name,"#39404a"), linestyle=style,
                  marker=None, linewidth=2, label=name)


def decorate(fig, axes):
    for ax in axes.flat:
        ax.spines[["top","right"]].set_visible(False)
        ax.grid(axis="y", alpha=.22)
        ax.set_axisbelow(True)
        ax.tick_params(labelsize=9)


def figures(assets, trajectories, rows, settings):
    target = min(settings["targets_m"], key=lambda d:abs(d-2))
    marker, end = settings["fault_onset_s"], settings["duration_s"]
    conditions = list(settings["conditions"])
    fig, axes = plt.subplots(2,3,figsize=(12,6.4),sharex=True,sharey="row")
    fig.subplots_adjust(left=.075,right=.985,bottom=.095,top=.86,hspace=.13,wspace=.10)
    for j, side in enumerate(["healthy","port","starboard"]):
        axes[0,j].set_title({"healthy":"Both motors healthy","port":"Port fault","starboard":"Starboard fault"}[side])
        for name in NAMES:
            for cond in conditions:
                if not cond.startswith(side):
                    continue
                log = trajectories[name,target,cond]
                style = "--" if cond.endswith("75") else "-"
                axes[0,j].plot(log["t"],log["distance"],style,color=COLORS[name],lw=1.9)
                axes[1,j].plot(log["t"],np.rad2deg(log["theta"]),style,color=COLORS[name],lw=1.9)
        for i,ax in enumerate(axes[:,j]):
            ax.axvline(marker,c="#4e5261",ls=":",lw=1.3)
            center, tol = (target,.10) if i==0 else (0,5)
            ax.axhspan(center-tol,center+tol,color="#c9cec9",alpha=.38,zorder=0)
            ax.axhline(center,color="#6b706e",lw=.8)
            ax.set_xlim(0,end)
        axes[1,j].set_xlabel("Simulation time (s)")
    axes[0,0].set_ylabel("Wall distance (m)")
    axes[1,0].set_ylabel("Heading error (deg)")
    handles=[key(n) for n in NAMES]+[key("75% power","--"),key("50% power / healthy"),key("Fault marker",":")]
    fig.legend(handles=handles,loc="upper center",ncol=5,frameon=False,fontsize=9)
    decorate(fig,axes)
    fig.savefig(assets/"wall-approach.png",dpi=175); plt.close(fig)

    targets=settings["targets_m"]
    fig,axes=plt.subplots(2,len(targets),figsize=(12,6.4),sharey="row",sharex=True,
                          squeeze=False,layout="constrained")
    lookup={(r["controller"],r["target_m"],r["condition"]):r for r in rows}
    index=np.arange(len(conditions))
    for j,target_value in enumerate(targets):
        axes[0,j].set_title(f"{target_value:g} m target")
        for name,offset,symbol in zip(NAMES,[-.11,.11],["o","s"]):
            for k,condition in enumerate(conditions):
                row=lookup[name,target_value,condition]
                settled=bool(row["success"])
                axes[0,j].scatter(k+offset,row["settling_s"] if settled else end-marker,
                                  color=COLORS[name],marker=symbol if settled else "X",s=44)
                axes[1,j].scatter(k+offset,100*row["overshoot_m"],color=COLORS[name],marker=symbol,s=44)
        axes[0,j].set_ylim(0,end-marker+1)
        axes[1,j].set_xticks(index,[c.replace("starboard","S ").replace("port","P ").title()
                                    for c in conditions],rotation=28,ha="right")
        axes[1,j].set_xlim(-.5,len(conditions)-.5)
    axes[0,0].set_ylabel("Settling after marker (s)")
    axes[1,0].set_ylabel("Distance overshoot (cm)")
    maximum=max(100*r["overshoot_m"] for r in rows)
    axes[1,0].set_ylim(-.025 if maximum==0 else -maximum*.05,max(0.1,maximum*1.15))
    handles=[Line2D([],[],color=COLORS[n],marker=s,ls="",label=n) for n,s in zip(NAMES,["o","s"])]
    handles.append(Line2D([],[],color="#404040",marker="X",ls="",label="Unreached"))
    axes[0,len(targets)//2].legend(handles=handles,loc="lower center",bbox_to_anchor=(.5,1.15),
                                    ncol=3,frameon=False)
    decorate(fig,axes)
    fig.savefig(assets/"performance.png",dpi=175); plt.close(fig)

    fig,axes=plt.subplots(2,2,figsize=(10.8,6.8),sharex=True,sharey=True,layout="constrained")
    for j,condition in enumerate(["port50","starboard50"]):
        axes[0,j].set_title(("Port" if j==0 else "Starboard")+" at 50% modeled shaft power")
        for i,side in enumerate(["p","s"]):
            ax=axes[i,j]
            for name in NAMES:
                log=trajectories[name,target,condition]
                ax.plot(log["t"],log["req_"+side],"--",lw=2,color=COLORS[name])
                ax.plot(log["t"],log["del_"+side],lw=1.2,color=COLORS[name])
            ax.axvline(marker,color="#555",ls=":",lw=1)
            for limit in (-10,10):
                ax.axhline(limit,color="#777",ls=":",lw=1)
            ax.set_xlim(0,end)
            if i==1: ax.set_xlabel("Simulation time (s)")
    axes[0,0].set_ylabel("Port thrust (N)")
    axes[1,0].set_ylabel("Starboard thrust (N)")
    handles=[key(n) for n in NAMES]+[key("Requested","--"),key("Delivered")]
    axes[0,0].legend(handles=handles,loc="lower left",bbox_to_anchor=(0,1.16),ncol=4,frameon=False)
    decorate(fig,axes)
    fig.savefig(assets/"motor-thrust.png",dpi=175); plt.close(fig)
