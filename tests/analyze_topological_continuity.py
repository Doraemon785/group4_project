#!/usr/bin/env python3
"""Measure actual velocity at straight rolling-target updates in a lap trace."""
import argparse
import json
from pathlib import Path
import numpy as np


def main():
    parser=argparse.ArgumentParser();parser.add_argument('report');args=parser.parse_args()
    report=json.loads(Path(args.report).read_text())
    mission=report['/mission/state'];commands=np.asarray(report['velocity_commands'])
    samples=report['mission_samples'];windows=[];seen=set()
    for item in samples:
        index=item['updates'];stamp=item['wall_stamp'];goal=item['goal']
        if index in seen:continue
        seen.add(index)
        if index<=1 or not goal or goal['kind']!='advance' or item['phase']!='running' or item['hold']:continue
        vicinity=[s for s in samples if abs(s['wall_stamp']-stamp)<1.]
        if any(s['phase']!='running' or s['hold'] or not s['goal'] or s['goal']['kind']!='advance'
               or s['corners']!=item['corners'] for s in vicinity):continue
        values=commands[(commands[:,0]>=stamp-.15)&(commands[:,0]<=stamp+.30)]
        if len(values)>5 and np.max(np.abs(values[:,2]))<.15:
            windows.append(dict(update=index,minimum_vx=float(values[:,1].min()),mean_vx=float(values[:,1].mean())))
    summary=dict(public_actions=mission['goal_count'],rolling_updates=mission['goal_updates'],
        straight_update_windows=len(windows),zero_speed_windows=sum(w['minimum_vx']<.005 for w in windows),
        minimum_straight_vx=min(w['minimum_vx'] for w in windows),windows=windows,
        physical_return_error_m=report['physical_return_error_m'],elapsed_wall_seconds=report['elapsed_wall_seconds'])
    Path(args.report+'.continuity.json').write_text(json.dumps(summary,indent=2))
    assert mission['phase']=='done' and mission['goal_count']==1
    assert len(windows)>10 and summary['zero_speed_windows']==0,summary
    print(json.dumps({k:v for k,v in summary.items() if k!='windows'},indent=2))


if __name__=='__main__':main()
