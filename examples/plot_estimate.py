#!/usr/bin/env python3
import argparse,csv
from pathlib import Path
import matplotlib.pyplot as plt
p=argparse.ArgumentParser();p.add_argument("csv");p.add_argument("--output",default="artifacts/kalman.png");a=p.parse_args()
with open(a.csv,newline="",encoding="utf-8") as f:r=list(csv.DictReader(f))
t=[float(x["time_s"]) for x in r];truth=[float(x["true_position_m"]) for x in r];meas=[float(x["measurement_m"]) for x in r];est=[float(x["estimated_position_m"]) for x in r]
fig,ax=plt.subplots();ax.plot(t,truth,label="truth");ax.scatter(t,meas,s=7,alpha=.25,label="measurement");ax.plot(t,est,label="estimate");ax.set_xlabel("time (s)");ax.set_ylabel("position (m)");ax.set_title("Kalman state estimation");ax.legend();ax.grid(True,alpha=.25);Path(a.output).parent.mkdir(parents=True,exist_ok=True);fig.savefig(a.output,dpi=160,bbox_inches="tight")
