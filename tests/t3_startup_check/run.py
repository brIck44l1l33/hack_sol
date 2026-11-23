#!/usr/bin/env python3
"""Start an observer and a FRESH Participant against an already running sim-only.

Host requirements: Python standard library and Docker CLI. ROS runs in the image.
Only containers created and labelled by this run are stopped/removed.
"""
import argparse
from datetime import datetime
import json
import os
from pathlib import Path
import subprocess
import sys
import time
import uuid

HERE = Path(__file__).resolve().parent
OWNER_KEY = 'go1.t3.audit.owner'
XML = '''<CycloneDDS xmlns="https://cdds.io/config"><Domain id="any"><General>
<Interfaces><NetworkInterface name="lo" multicast="true"/></Interfaces>
<AllowMulticast>spdp</AllowMulticast><EnableMulticastLoopback>true</EnableMulticastLoopback>
</General><Discovery><ParticipantIndex>none</ParticipantIndex></Discovery>
<Internal><SocketReceiveBufferSize max="10MB"/></Internal></Domain></CycloneDDS>'''


def docker(*args, check=True):
    return subprocess.run(['docker', *map(str, args)], check=check, text=True,
                          capture_output=True, timeout=30)


def inspect(name):
    return json.loads(docker('inspect', name).stdout)[0]


def wait_json(path, predicate, seconds=20):
    deadline = time.monotonic()+seconds
    while time.monotonic() < deadline:
        try:
            value = json.loads(path.read_text(encoding='utf-8'))
            if predicate(value):
                return value
        except (FileNotFoundError, json.JSONDecodeError):
            pass
        time.sleep(0.1)
    raise TimeoutError(f'Timed out waiting for {path.name}; see observer.log')


def has_node(graph, topic, kind, name):
    return any(n.rsplit('/', 1)[-1] == name for n in graph.get(topic, {}).get(kind, []))


def evaluate(report):
    events = report['events_since_origin_s']
    graph = report['graph']
    links = {
        'test_publisher_to_controller': has_node(graph, '/cmd_vel', 'subscribers', 'go1_rl_controller'),
        'state_to_controller': has_node(graph, '/lowstate', 'subscribers', 'go1_rl_controller'),
        'controller_to_safety': (has_node(graph, '/lowcmd_bare', 'publishers', 'go1_rl_controller')
                                 and has_node(graph, '/lowcmd_bare', 'subscribers', 'go1_safety')),
        'safety_to_simulator': (has_node(graph, '/lowcmd', 'publishers', 'go1_safety')
                                and has_node(graph, '/lowcmd', 'subscribers', 'go1_mujoco')),
        'safety_feedback_to_controller': has_node(graph, '/lowcmd', 'subscribers', 'go1_rl_controller'),
    }
    required = ['controller_received_command', 'controller_received_state',
                'policy_enabled', 'first_lowcmd_bare', 'matched_safe_output',
                'actuator_response_observed']
    missing = [name for name in required if name not in events]
    report['graph_links'] = links
    report['missing_events'] = missing
    report['local_integration_pass'] = bool(
        not missing and all(links.values())
        and report['policy_startup_status'] == 'PASS_LOCAL'
        and report['single_bare_and_safe_publisher']
        and report['safe_messages_with_invalid_fields_or_bounds'] == 0
        and not report['clock_reset_during_test'])
    return report


def main():
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument('--sim-container', required=True)
    parser.add_argument('--image', default='hack_sol:dev')
    parser.add_argument('--speed', type=float, help='Default: preferred_speed_mps from image ping')
    parser.add_argument('--duration', type=float, default=8.0)
    parser.add_argument('--output-dir', type=Path)
    args = parser.parse_args()
    if not 3 <= args.duration <= 30:
        parser.error('duration must be between 3 and 30 simulation seconds')
    sim = inspect(args.sim_container)
    if not sim['State']['Running']:
        parser.error('Simulator container is not running')
    env = dict(item.split('=', 1) for item in sim['Config']['Env'] if '=' in item)
    domain = env.get('ROS_DOMAIN_ID')
    if domain is None:
        parser.error('ROS_DOMAIN_ID not found in Simulator environment')
    ping = json.loads(docker('run', '--rm', '--network', 'none', '--entrypoint',
                             '/entrypoint.sh', args.image, 'ping').stdout)
    if 'T3' not in ping.get('supported_tasks', []):
        parser.error('Image ping does not declare T3')
    speed = args.speed if args.speed is not None else ping.get('preferred_speed_mps')
    if type(speed) not in (int, float) or not 0.1 <= speed <= 0.6:
        parser.error('Test speed must be 0.1..0.6 m/s; check ping or pass --speed')
    token = uuid.uuid4().hex[:10]
    result_dir = (args.output_dir or HERE.parents[1]/'audit_results'/
                  (datetime.now().strftime('%Y%m%d_%H%M%S')+'_'+token)).resolve()
    result_dir.mkdir(parents=True, exist_ok=False)
    observer = 'go1-t3-audit-'+token
    participant = 'go1-t3-probe-'+token
    created = []
    common = ['--platform', 'linux/amd64', '--network', 'host',
              '--label', f'{OWNER_KEY}={token}',
              '-e', f'ROS_DOMAIN_ID={domain}', '-e', 'RMW_IMPLEMENTATION=rmw_cyclonedds_cpp',
              '-e', 'ROS_LOCALHOST_ONLY=0', '-e', f'CYCLONEDDS_URI={XML}',
              '-e', 'ROS_LOG_DIR=/tmp/ros_log']
    print(f'Using domain={domain}, speed={speed}; report directory: {result_dir}', flush=True)
    try:
        docker('create', '--name', observer, *common, '--user', f'{os.getuid()}:{os.getgid()}',
               '--mount', f'type=bind,src={HERE},dst=/audit,readonly',
               '--mount', f'type=bind,src={result_dir},dst=/results',
               '--entrypoint', '/bin/bash', args.image, '-c',
               'source /opt/ros/humble/setup.bash && '
               'source /opt/unitree_ws/install/setup.bash && '
               'exec python3 /audit/monitor.py --output /results '
               f'--speed {speed} --duration {args.duration}')
        created.append(observer)
        docker('start', observer)
        snapshot = wait_json(result_dir/'snapshot.json', lambda s:
            s.get('clock_s') is not None and s.get('clock_age_wall_s', 100) < 0.25
            and bool(s.get('graph', {}).get('/lowstate', {}).get('publishers')))
        # Wait for discovery to expose an accidentally running old Participant.
        time.sleep(1.0)
        snapshot = json.loads((result_dir/'snapshot.json').read_text())
        for topic in ('/lowcmd_bare', '/lowcmd'):
            if snapshot['graph'][topic]['publishers']:
                raise RuntimeError(f'{topic} already has publishers. Use a fresh --sim-only run.')
        other_cmd = [n for n in snapshot['graph']['/cmd_vel']['publishers']
                     if n.rsplit('/', 1)[-1] != 't3_startup_audit']
        if other_cmd:
            raise RuntimeError('Another cmd_vel publisher is active: stop it before testing')
        docker('create', '--name', participant, *common,
               '--entrypoint', '/entrypoint.sh', args.image, 'T3')
        created.append(participant)
        (result_dir/'arm.json').write_text(json.dumps({'owner': token}))
        marked = wait_json(result_dir/'snapshot.json', lambda s: s.get('origin_s') is not None)
        print(f'Local t0={marked["origin_s"]:.6f} s; starting fresh Participant', flush=True)
        docker('start', participant)
        report = wait_json(result_dir/'report.json', lambda _: True, seconds=60)
        report['image_ping'] = ping
        report['test_speed_mps'] = speed
        report = evaluate(report)
        (result_dir/'report.json').write_text(json.dumps(report, ensure_ascii=False, indent=2)+'\n')
        print(json.dumps({key: report[key] for key in (
            'policy_startup_status', 'policy_startup_s', 'local_integration_pass',
            'events_since_origin_s', 'missing_events', 'graph_links')},
            ensure_ascii=False, indent=2), flush=True)
        return 0 if report['local_integration_pass'] else 1
    finally:
        # Never stop/restart the caller's Simulator or any pre-existing container.
        for name in reversed(created):
            try:
                state = inspect(name)
                if (state['Config'].get('Labels') or {}).get(OWNER_KEY) != token:
                    continue
                if state['State']['Running']:
                    docker('stop', '--time', '3', name, check=False)
                logs = docker('logs', '--timestamps', name, check=False)
                log_name = 'observer.log' if name == observer else 'participant.log'
                (result_dir/log_name).write_text(logs.stdout+logs.stderr, encoding='utf-8')
                docker('rm', name, check=False)
            except (subprocess.SubprocessError, OSError, ValueError) as exc:
                print(f'Could not finish cleanup for {name}: {exc}', file=sys.stderr)
        print(f'Results: {result_dir}', flush=True)


if __name__ == '__main__':
    try:
        sys.exit(main())
    except (subprocess.SubprocessError, RuntimeError, TimeoutError, ValueError, OSError) as exc:
        detail = (exc.stderr or exc.stdout or str(exc)) if isinstance(exc, subprocess.CalledProcessError) else str(exc)
        print(f'T3 audit failed: {detail}', file=sys.stderr)
        sys.exit(2)
