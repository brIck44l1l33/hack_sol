#!/usr/bin/env python3
"""Compare external reports; do not interpret a partial window as a completed run."""
import argparse
import json
from pathlib import Path

def compare(reports):
    issues=[]
    for item in reports:
        if not item.get('run_metrics',{}).get('full_mission_observed'):issues.append('A report does not cover idle -> active -> terminal; elapsed time is incomplete.')
        if len(item.get('configuration_hashes',{}))<3:issues.append('Configuration identity is incomplete.')
    a,b=reports
    for key in ('final_goal',):
        if a.get('run_metrics',{}).get(key)!=b.get('run_metrics',{}).get(key):issues.append('Different '+key)
    if a.get('configuration_hashes')!=b.get('configuration_hashes'):issues.append('Different base configuration, geometry or lattice.')
    if a.get('simulator_image')!=b.get('simulator_image') or not a.get('simulator_image'):issues.append('Simulator image identity differs or is missing.')
    return {'comparison_limits':sorted(set(issues)),
        'same_track_reset_required':'Use the same world, initial pose and goal in two fresh simulator runs.',
        'runs':[item.get('run_metrics',{}) for item in reports]}

def main():
    parser=argparse.ArgumentParser(description=__doc__);parser.add_argument('reports',nargs=2,type=Path);a=parser.parse_args()
    print(json.dumps(compare([json.loads(p.read_text()) for p in a.reports]),ensure_ascii=False,indent=2))
if __name__=='__main__':main()
