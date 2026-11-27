#!/usr/bin/env python3
"""Build/run ROS-independent T4 math suites with the real Eigen/InEKF sources."""
import argparse
from pathlib import Path
import shutil
import subprocess
import tempfile


def main():
    p=argparse.ArgumentParser(description=__doc__)
    p.add_argument('--build-dir',type=Path)
    p.add_argument('--eigen',type=Path)
    a=p.parse_args();root=Path(__file__).resolve().parents[1]/'src/go1_odometry'
    eigen=a.eigen or next((x for x in (Path('/usr/include/eigen3'),Path('/usr/local/include/eigen3')) if (x/'Eigen/Core').is_file()),None)
    if eigen is None or not (eigen/'Eigen/Core').is_file():p.error('Eigen headers not found; use --eigen PATH')
    compiler=shutil.which('g++')
    if compiler is None:p.error('g++ is required')
    build=a.build_dir or Path(tempfile.mkdtemp(prefix='t4-math-'))
    build.mkdir(parents=True,exist_ok=True)
    flags=[compiler,'-std=c++17','-O1','-g0','-DINEKF_USE_MUTEX=0','-I'+str(eigen),'-I'+str(root/'include'),'-I'+str(root/'vendor/inekf/include')]
    objects=[]
    for name in ('InEKF','RobotState','NoiseParams','LieGroup','inekf_core'):
        src=root/('src/inekf_core.cpp' if name=='inekf_core' else 'vendor/inekf/src/'+name+'.cpp')
        obj=build/(name+'.o');print('BUILD',name,flush=True)
        subprocess.run(flags+['-c',str(src),'-o',str(obj)],check=True);objects.append(str(obj))
    for name in ('inekf_test','acceleration_test','core_test','contact_test','vertical_test'):
        exe=build/name;linked=objects if name in ('inekf_test','vertical_test') else []
        print('TEST',name,flush=True)
        subprocess.run(flags+[str(root/'test'/(name+'.cpp')),*linked,'-o',str(exe)],check=True)
        subprocess.run([str(exe)],check=True)
    print('All 5 native T4 math suites passed. ROS nodes/Gazebo are not exercised by this script.',flush=True)


if __name__=='__main__':main()
