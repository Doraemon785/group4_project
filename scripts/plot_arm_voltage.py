#!/usr/bin/env python3
"""Render a saved arm-voltage CSV; gaps remain gaps, including timeouts."""
import argparse
import csv
from datetime import datetime, timedelta
import math
from pathlib import Path
import statistics

import matplotlib
matplotlib.use('Agg')
import matplotlib.dates as mdates
import matplotlib.pyplot as plt

NAMES=('waist','shoulder','elbow','wrist_angle')

def parse(path):
    rows=[]
    with path.open(newline='',encoding='utf-8') as f:
        for row in csv.DictReader(f):
            try:t=datetime.fromisoformat(row['time_local'])
            except (KeyError,ValueError):continue
            values={}
            for name in NAMES:
                try:
                    v=float(row[name+'_volts']);values[name]=v if math.isfinite(v) else math.nan
                except (KeyError,TypeError,ValueError):values[name]=math.nan
            rows.append((t,values))
    rows.sort(key=lambda row:row[0])
    return rows

def series(rows, max_gap):
    # Handle files spanning both 1 Hz and 5 Hz sessions without incorrectly
    # breaking the older portion merely because the overall median changed.
    intervals=[(b[0]-a[0]).total_seconds() for a,b in zip(rows,rows[1:])]

    times=[];values={name:[] for name in NAMES};previous=None
    for index,(t,readings) in enumerate(rows):
        nearby=[v for v in intervals[max(0,index-11):min(len(intervals),index+10)] if 0<v<=10]
        threshold=max_gap if max_gap>0 else 3*(statistics.median(nearby) if nearby else 1.0)
        if previous is not None and (t-previous).total_seconds()>threshold:
            times.append(previous+timedelta(microseconds=1))
            for name in NAMES:values[name].append(math.nan)
        times.append(t)
        for name in NAMES:values[name].append(readings[name])
        previous=t
    return times,values

def main():
    p=argparse.ArgumentParser(description=__doc__);p.add_argument('csv',type=Path);p.add_argument('--output',type=Path,required=True);p.add_argument('--max-gap',type=float,default=0.0,help='Gap in seconds; 0 uses three times median observed interval')
    args=p.parse_args();rows=parse(args.csv)
    if not rows:raise SystemExit('No timestamped samples found')
    gap=args.max_gap
    times,values=series(rows,gap);fig,ax=plt.subplots(figsize=(12,5),constrained_layout=True)
    for name in NAMES:ax.plot(times,values[name],label=name,linewidth=1)
    ax.set(title='Servo input voltage',xlabel='Local time',ylabel='Voltage (V)');ax.grid(True,alpha=.3);ax.legend(ncol=4)
    ax.xaxis.set_major_formatter(mdates.DateFormatter('%H:%M:%S',tz=times[0].tzinfo));ax.tick_params(axis='x', labelrotation=25)
    args.output.parent.mkdir(parents=True,exist_ok=True);fig.savefig(args.output,dpi=150);plt.close(fig)
    print(f'{len(rows)} records; missing samples and long gaps left blank: {args.output}')
if __name__=='__main__':main()
