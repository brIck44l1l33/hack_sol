#!/usr/bin/env python3
"""Optional developer tool; shipped primitives need no generation at build/runtime.
Requires numpy, matplotlib and Rtree in the developer's Python environment.
"""
import json
from pathlib import Path
import sys

root=Path(__file__).resolve().parents[1]
source=root/'third_party/nav2_lattice_humble'
sys.path.insert(0,str(source))
from lattice_generator import LatticeGenerator
from generate_motion_primitives import write_to_json

if __name__=='__main__':
    config=json.loads((source/'go1_config.json').read_text())
    output=root/'src/go1_navigation/config/go1_omni_lattice.json'
    write_to_json(output,LatticeGenerator(config).run(),config)
    print(output)
