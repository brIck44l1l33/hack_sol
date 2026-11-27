#!/usr/bin/env python3
"""Install T5 0.1.43 in place, retaining body geometry and already broader soft cost fields."""
import argparse
import hashlib
import math
import copy
from pathlib import Path
import re
import shutil
import yaml

MISSION_PARAMETERS={
    'unchecked_reverse_on_stall':'true',
    'frontier_handover_m':'0.40','frontier_handover_progress_m':'0.12',
    'frontier_recovery_limit':'3','frontier_recovery_attempt_limit':'8',
    'use_depth_obstacles':'false',
    'lateral_release_enabled':'true',
    'narrow_passage_enabled':'true','narrow_passage_max_width_m':'0.0',
    'fuzzy_recovery':'true','front_facing_navigation':'true',
    'recovery_only_when_stuck':'true','checked_retreat_enabled':'true','local_rrt_enabled':'true','local_rrt_budget_s':'0.35',
    'information_aware_exploration':'true','frontier_min_unknown_area_m2':'0.08',
    'frontier_reject_low_information':'true','frontier_decision_period_s':'1.0',
    'frontier_turn_weight':'0.35','frontier_tight_weight':'1.0',
    'balanced_navigation':'true','egress_enabled':'true',
    'recovery_attempts':'0','retreat_on_stall':'true','recovery_max_total':'0',
    'forward_recovery_enabled':'true','forward_recovery_distance_m':'0.20',
    'forward_recovery_speed_mps':'0.10','forward_recovery_duration_s':'3.0',
    'frontier_pose_validation':'true','frontier_adaptive_clearance':'true',
    'frontier_max_plan_checks':'4','coupled_corner_enabled':'true',
    'corner_search_radius_m':'1.0','corner_duration_s':'20.0',
    'frontier_view_range_m':'2.5','frontier_view_fov_rad':'2.1',
    'frontier_min_new_boundary_m':'0.25','frontier_information_weight':'2.0',
    'frontier_goal_weight':'0.6','frontier_backtrack_penalty':'1.5',
}


def merge_nav(text,template=None):
    if template is None:template=(Path(__file__).resolve().parents[1]/'src/go1_navigation/config/nav2.yaml').read_text()
    for name in ('controller_server','planner_server'):
        pattern=rf'(?ms)^  {name}:\n.*?(?=^  [A-Za-z_][^\n]*:\n|\Z)'
        old=re.search(pattern,text);new=re.search(pattern,template)
        if not old or not new:raise ValueError(name+' section not found')
        text=text[:old.start()]+new.group()+text[old.end():]

    pattern=r'(?ms)(^  behavior_server:\n)(.*?)(?=^  [A-Za-z_][^\n]*:\n|\Z)'
    match=re.search(pattern,text)
    if not match:raise ValueError('behavior_server section not found')
    body=match.group(2)
    for name,plugin in (('spin','nav2_behaviors/Spin'),('drive_on_heading','nav2_behaviors/DriveOnHeading')):
        if not re.search(rf'(?m)^      - {name}[ \t]*$',body):
            pattern_list=r'(?m)(^      behavior_plugins:\n(?:      - [^\n]+\n)+)'
            body,n=re.subn(pattern_list,lambda m:m.group(1)+f'      - {name}\n',body)
            if n!=1:raise ValueError('behavior_plugins list not found or duplicated')
        if not re.search(rf'(?m)^      {name}:',body):
            body=body.rstrip()+f'\n      {name}:\n        plugin: {plugin}\n'
        elif not re.search(rf'(?ms)^      {name}:\n        plugin: {re.escape(plugin)}(?:\n|$)',body):
            raise ValueError('existing '+name+' uses a different plugin')
    text=text[:match.start(2)]+body+text[match.end(2):]
    return wider_corner_config(lidar_navigation_config(text))


def wider_corner_config(text):
    """Use a moderate soft field while retaining footprint and stop envelopes.

    Keep a user's field if it is already wider or has a gentler decay.
    Inflation radius is a preference field, not extra lethal padding.
    """
    config=yaml.safe_load(text);nav=config['t5_nav']
    for name in ('local_costmap','global_costmap'):
        inflation=nav[name][name]['ros__parameters']['inflation_layer']
        radius=float(inflation['inflation_radius']);decay=float(inflation['cost_scaling_factor'])
        if not all(math.isfinite(v) and v>0 for v in (radius,decay)):
            raise ValueError('invalid inflation tuning: '+name)
        # The shipped 0.1.38 pair was too strong: migrate it explicitly.
        # Bounds alone would silently retain 0.85 / 5 on an existing install.
        if math.isclose(radius,.85,abs_tol=1e-9) and math.isclose(decay,5.,abs_tol=1e-9):
            radius,decay=.65,12.
        inflation['inflation_radius']=max(.65,radius)
        inflation['cost_scaling_factor']=min(12.,decay)
    return yaml.safe_dump(config,sort_keys=False,allow_unicode=True)


def lidar_navigation_config(text):
    config=yaml.safe_load(text);nav=config['t5_nav']
    for name in ('local_costmap','global_costmap'):
        layer=nav[name][name]['ros__parameters']['obstacle_layer']
        layer['observation_sources']='scan';layer.pop('depth',None)
        layer['scan']['inf_is_valid']=True
    monitor=nav['collision_monitor']['ros__parameters']
    monitor['observation_sources']=['scan'];monitor.pop('depth',None)
    # Humble ceases publishing STOP after stop_pub_timeout. Keep explicit zero
    # commands throughout the bounded mission, so guard sees the actual stop.
    monitor['stop_pub_timeout']=3600.
    narrow=copy.deepcopy(monitor)
    narrow['cmd_vel_out_topic']='/t5/cmd_narrow_checked'
    horizon=float(monitor['SlowZone']['time_before_collision'])
    if not math.isfinite(horizon) or horizon<=0:raise ValueError('invalid Collision Monitor approach horizon')
    narrow['SlowZone']['time_before_collision']=min(.3,horizon)
    narrow['StopZone']['polygon_pub_topic']='/t5/narrow_stop_zone'
    narrow['SlowZone']['polygon_pub_topic']='/t5/narrow_slow_zone'
    nav['narrow_collision_monitor']={'ros__parameters':narrow}
    return yaml.safe_dump(config,sort_keys=False,allow_unicode=True)


def merge_docker(text):
    # Touch only the optional MPPI layer/profile. Cached T4 and Nav2 apt
    # instructions remain byte-for-byte the same as in the user's Dockerfile.
    text=re.sub(r'(?m)^ARG T5_CONTROLLER_PROFILE=[^\n]*\n','',text)
    conditional=('ARG T5_CONTROLLER_PROFILE=dwb\n'
        'RUN if [[ "$T5_CONTROLLER_PROFILE" == mppi ]]; then \\\n'
        '        apt-get update && apt-get install -y --no-install-recommends ros-${ROS_DISTRO}-nav2-mppi-controller \\\n'
        '        && rm -rf /var/lib/apt/lists/*; \\\n'
        '    else test "$T5_CONTROLLER_PROFILE" = dwb; fi\n')
    lines=text.splitlines(keepends=True);output=[];i=0;found=False
    while i<len(lines):
        block=lines[i];i+=1
        if block.startswith('RUN '):
            while block.rstrip().endswith('\\') and i<len(lines):block+=lines[i];i+=1
            if 'ros-${ROS_DISTRO}-nav2-mppi-controller' in block:
                if not found:output.append(conditional);found=True
                continue
        output.append(block)
    text=''.join(output)
    if not found:
        marker='# ---- 1.';index=text.find(marker)
        if index<0:raise ValueError('Dockerfile source build marker not found')
        text=text[:index]+conditional+'\n'+text[index:]
    if 'ENV GO1_T5_CONTROLLER_PROFILE=' not in text:
        index=text.find('ARG GIT_SHA=')
        if index<0:raise ValueError('Dockerfile revision marker not found')
        text=text[:index]+'ENV GO1_T5_CONTROLLER_PROFILE=${T5_CONTROLLER_PROFILE}\n'+text[index:]
    text=text.replace('("dwb_core", "dwb_plugins", "dwb_critics")', '("dwb_core", "dwb_plugins", "dwb_critics", "nav2_rotation_shim_controller")')
    return text


def merge_mission(text):
    match=re.search(r'(?ms)(^go1_t5_mission:\n)(.*?)(?=^[^ \t#\n][^\n]*:\n|\Z)',text)
    if not match:raise ValueError('go1_t5_mission section not found')
    body=match.group(2)
    if not re.search(r'(?m)^  ros__parameters:',body):raise ValueError('mission parameters not found')
    for key,value in MISSION_PARAMETERS.items():
        pattern=rf'(?m)^    {re.escape(key)}:[^\n]*$'
        body,n=re.subn(pattern,f'    {key}: {value}',body)
        if n>1:raise ValueError('duplicate mission parameter: '+key)
        if not n:body=body.replace('  ros__parameters:\n','  ros__parameters:\n'+f'    {key}: {value}\n',1)
    config=yaml.safe_load(text[:match.start(2)]+body+text[match.end(2):])
    guard=config['go1_t5_command_guard']['ros__parameters']
    guard.update(use_depth_obstacles=False,require_depth=False,require_camera_health=False,unchecked_reverse_on_stall=True,unchecked_reverse_use_history=True)
    config.pop('go1_t5_perception',None)
    return yaml.safe_dump(config,sort_keys=False,allow_unicode=True)


def snapshot(root):
    return {p.relative_to(root).as_posix():hashlib.sha256(p.read_bytes()).hexdigest()
            for p in root.rglob('*') if p.is_file() and '__pycache__' not in p.parts}


def install(target,payload):
    target=Path(target).expanduser().resolve();payload=Path(payload).resolve()
    if target==payload:raise ValueError('extract the update into /tmp, not over the existing repository')
    nav=Path('src/go1_navigation/config/nav2.yaml');mission=Path('src/go1_navigation/config/mission.yaml')
    # Prepare and validate both merges BEFORE overwriting any file.
    old_nav=(target/nav).read_text();old_mission=(target/mission).read_text()
    template=(payload/nav).read_text() if (payload/nav).exists() else None
    new_nav=merge_nav(old_nav,template);new_mission=merge_mission(old_mission)
    docker=target/'docker/Dockerfile'
    old_docker=docker.read_text() if docker.exists() else None
    new_docker=merge_docker(old_docker) if old_docker is not None else None
    before=snapshot(target/'src/go1_odometry')
    backup=target/'docs'/'before_recovery_0.1.43';backup.mkdir(parents=True,exist_ok=True)
    for name,data in (('nav2.yaml',old_nav),('mission.yaml',old_mission),('Dockerfile',old_docker)):
        if data is None:continue
        p=backup/name
        if not p.exists():p.write_text(data)
    changed=[]
    for directory in ('src/go1_navigation','diagnostics','tests'):
        for source in (payload/directory).rglob('*'):
            if not source.is_file() or '__pycache__' in source.parts or source.suffix=='.pyc':continue
            relative=source.relative_to(payload)
            if relative in (nav,mission):continue
            destination=target/relative;destination.parent.mkdir(parents=True,exist_ok=True)
            shutil.copy2(source,destination);changed.append(relative)
    (target/nav).write_text(new_nav);(target/mission).write_text(new_mission)
    if new_docker is not None:docker.write_text(new_docker)
    for source in (payload/'docs').glob('T5_*.md'):
        shutil.copy2(source,target/'docs'/source.name)
    shutil.copy2(payload/'README.md',target/'README.md')
    (target/'tools').mkdir(exist_ok=True)
    helper=payload/'tools/install_recovery_update.py'
    if helper.exists():shutil.copy2(helper,target/'tools/install_recovery_update.py')
    assert snapshot(target/'src/go1_odometry')==before,'T4 files unexpectedly changed'
    files=[p for p in target.rglob('*') if p.is_file() and '__pycache__' not in p.parts
           and p.suffix!='.pyc' and p.name!='SHA256SUMS' and not any(v.startswith('.') for v in p.relative_to(target).parts)]
    (target/'SHA256SUMS').write_text(''.join(hashlib.sha256(p.read_bytes()).hexdigest()+'  '+p.relative_to(target).as_posix()+'\n' for p in sorted(files)))
    print('Installed T5 0.1.43 into',target)
    print('Frontier memory: failed approaches get finite cooldown only; search rejection diagnostics enabled.')
    print('Stall recovery: first a <=10cm checked lateral separation for shallow real overlap; requested 2s odometry return remains fallback.')
    print('Corner routes: moderate 0.65m / 12.0 soft field; old 0.85m / 5.0 pair migrated; checked path-heading alignment retained.')
    print('Preserved: footprint, padding, StopZone and T4; obstacle inputs switched to lidar only.')
    print('Cameras: RGB ArUco only; short checked lateral separation before longer exits.')
    print('Passage: measured midline, smooth tangent/yaw entry and continuous tracking; 0.10m/s with checked 0.3s CM.')
    print('Alignment: checked native Spin up to 20 degrees after return on the NEW route, and before tight entry.')
    print('Exploration: recent travel ranks before predicted information; low-gain visible continuations survive discovery and preflight; cooldowns do not force returns.')
    print('Recovery admission: confirmed standstill only; moving/turning navigation is not preempted by local geometry.')
    print('Normal DWB: forward-facing; checked lateral/backward recovery retained; local retreat memory enabled.')
    print('Free exit: eight checked directions; soft cost and unchanged minimum clearance do not forbid a free sweep; hard collisions remain forbidden.')
    print('Recovery inputs: bounded TF queues; fuzzy preference only among proven short exits.')
    print('Recovery: unlimited attempts per episode (0); no separate mission-wide cap; mission timeout retained.')


def main():
    parser=argparse.ArgumentParser(description=__doc__)
    parser.add_argument('--target',required=True)
    args=parser.parse_args()
    install(args.target,Path(__file__).resolve().parents[1])


if __name__=='__main__':main()
