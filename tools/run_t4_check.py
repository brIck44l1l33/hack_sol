#!/usr/bin/env python3
"""Run the existing T4 motion probe and immediately save its report on the host.

Run from Ubuntu/WSL while the organizer's Simulator and Participant are running.
No ROS installation on the host is required. Only the test drives /cmd_vel;
the estimator itself remains an observer.
"""
import argparse
from datetime import datetime
import json
import os
from pathlib import Path
import re
import subprocess
import tempfile
import uuid
from t4_identity import EXPECTED_VERSION,EXPECTED_ALGORITHM,compatible_identity


def participant(requested=None):
    if requested:
        candidate=requested
    else:
        result=subprocess.run(['docker','ps','--format','{{.ID}} {{.Names}}'],
                              check=True,text=True,capture_output=True)
        candidates=[row.split()[0] for row in result.stdout.splitlines()
                    if len(row.split())==2 and
                    re.fullmatch(r'go1-local-.*-participant',row.split()[1])]
        if len(candidates)!=1:
            raise RuntimeError('Expected one running Participant; use --participant NAME when several pairs are running')
        candidate=candidates[0]
    data=json.loads(subprocess.run(['docker','inspect',candidate],check=True,
                                  text=True,capture_output=True).stdout)[0]
    if not data['State']['Running']:
        raise RuntimeError('Participant is not running')
    command=(data['Config'].get('Entrypoint') or [])+(data['Config'].get('Cmd') or [])
    if 'T4' not in command:
        raise RuntimeError('Selected container was not launched with T4')
    return data['Id']


def verify_identity(container):
    source=Path(__file__).with_name('t4_identity.py').read_text()
    result=subprocess.run(['docker','exec','-i','--user','ros',container,'python3','-'],
                          input=source,text=True,capture_output=True,check=False)
    if result.returncode:
        raise RuntimeError('Participant has no current build identity; launch hack_sol:t4-imu-accel_dorab before testing')
    identity=json.loads(result.stdout)
    if not compatible_identity(identity):
        raise RuntimeError(f'Wrong Participant capabilities: {identity}; expected T4 acceleration pipeline and compatible fusion')
    image=json.loads(subprocess.run(['docker','inspect',container],check=True,text=True,capture_output=True).stdout)[0]
    identity.update(container_image_reference=image['Config']['Image'],container_image_id=image['Image'])
    print('VERIFIED BUILD:',identity['solution_version'],identity.get('fusion_algorithm'),identity['sensor_algorithm'],flush=True)
    return identity



def stage_probe(container):
    """Write test helpers only under a unique /tmp directory, as ros."""
    staging='/tmp/t4_probe_tools_'+uuid.uuid4().hex
    names=('check_t4_live.py','t4_metrics.py','t4_identity.py','t4_trajectory.py')
    payload={name:Path(__file__).with_name(name).read_text() for name in names}
    script=("import json,sys; from pathlib import Path; "
            "root=Path(sys.argv[1]); root.mkdir(mode=0o700); data=json.load(sys.stdin); "
            "assert set(data)=={'check_t4_live.py','t4_metrics.py','t4_identity.py','t4_trajectory.py'}; "
            "[(root/name).write_text(value) for name,value in data.items()]")
    subprocess.run(['docker','exec','-i','--user','ros',container,'python3','-c',script,staging],
                   input=json.dumps(payload),text=True,check=True)
    return staging


def run_check(container,output,side=1.,observe_only=False,identity=None,trajectory='square'):
    output=Path(output).expanduser().resolve()
    if output.exists():
        raise FileExistsError(f'Report already exists; choose another --output: {output}')
    output.parent.mkdir(parents=True,exist_ok=True)
    if trajectory != 'square':raise ValueError('Unknown trajectory')
    remote='/tmp/t4_host_probe_'+uuid.uuid4().hex+'.json'
    staging=stage_probe(container)
    command=('source /opt/ros/humble/setup.bash && '
             'source /opt/unitree_ws/install/setup.bash && '
             'source /opt/solution/install/setup.bash && '
             f'python3 {staging}/check_t4_live.py '
             f'--trajectory {trajectory} --side-m {float(side):.9g} --output {remote}'
             +(' --observe-only' if observe_only else ''))
    print('Participant:',container,flush=True)
    print('Keep the organizer launch terminal running until REPORT SAVED appears.',flush=True)
    status=1
    try:
        status=subprocess.run(['docker','exec','--user','ros',container,'bash','-c',command],
                              check=False).returncode
    finally:
        # Copy even when the probe returns an error; do not wait for manual cp.
        with tempfile.NamedTemporaryFile(prefix='.t4-report-',suffix='.json',
                                         dir=output.parent,delete=False) as file:
            temporary=Path(file.name)
        try:
            copied=subprocess.run(['docker','cp',container+':'+remote,str(temporary)],check=False)
            if copied.returncode:
                raise RuntimeError(f'Probe exit={status}; no report was produced. See its error above; keep the organizer running.')
            with temporary.open() as file:
                report=json.load(file)  # Refuse a truncated/invalid result.
            if identity is not None:
                report['runtime_identity']=identity
                temporary.write_text(json.dumps(report,indent=2,ensure_ascii=False,allow_nan=False)+'\n')
            # link() refuses to overwrite a report created by another process.
            os.link(temporary,output)
        finally:
            temporary.unlink(missing_ok=True)
        print('REPORT SAVED:',output,flush=True)
    return status


def main():
    parser=argparse.ArgumentParser(description=__doc__)
    parser.add_argument('--participant',help='Participant container name or ID')
    parser.add_argument('--side-m',type=float,default=1.)
    parser.add_argument('--trajectory',choices=('square',),default='square')
    parser.add_argument('--observe-only',action='store_true')
    parser.add_argument('--output',type=Path,default=None)
    args=parser.parse_args()
    if not .5<=args.side_m<=3:
        parser.error('--side-m must be 0.5..3')
    output=args.output or Path.home()/'projects'/'t4_reports'/(
        't4_'+datetime.now().astimezone().strftime('%Y%m%d_%H%M%S_')+uuid.uuid4().hex[:8]+'.json')
    try:
        container=participant(args.participant)
        identity=verify_identity(container)
        return run_check(container,output,args.side_m,args.observe_only,identity,args.trajectory)
    except (OSError,ValueError,RuntimeError,subprocess.SubprocessError) as exc:
        print('ERROR:',exc,flush=True)
        return 1


if __name__=='__main__':
    raise SystemExit(main())
