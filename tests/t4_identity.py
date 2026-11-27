#!/usr/bin/env python3
"""Identify the installed Participant sources without starting ROS or motion."""
import argparse
import hashlib
import json
from pathlib import Path
import xml.etree.ElementTree as ET

EXPECTED_VERSION='0.4.2'
SUPPORTED_VERSIONS=('0.3.2','0.4.0','0.4.1','0.4.2')
EXPECTED_ALGORITHM='contact_position_interval'


def read_identity(root='/opt/solution'):
    root=Path(root);package=root/'src/go1_odometry'
    version=ET.parse(package/'package.xml').getroot().findtext('version')
    source=(package/'src/sensor_node.cpp').read_text()
    selected=[package/'src/sensor_node.cpp',package/'src/output_node.cpp',
              package/'include/go1_odometry/contact_kinematics.hpp',
              package/'config/sensors.yaml',package/'config/ekf.yaml',
              package/'include/go1_odometry/imu_acceleration.hpp']
    fusion_source=package/'src/inekf_node.cpp'
    launch=(package/'launch/t4_odometry.launch.py').read_text()
    fusion='contact_aided_riekf' if fusion_source.exists() and 'contact_aided_riekf' in fusion_source.read_text() and "executable='inekf_node'" in launch else 'robot_localization_ekf'
    if fusion=='contact_aided_riekf':
        selected += [fusion_source,package/'src/inekf_core.cpp',package/'include/go1_odometry/inekf_core.hpp']
        selected += sorted((package/'vendor/inekf').rglob('*.cpp'))+sorted((package/'vendor/inekf').rglob('*.h'))
    gravity_header=package/'include/go1_odometry/gravity_calibration.hpp'
    if gravity_header.exists():selected.append(gravity_header)
    digest=hashlib.sha256()
    for path in selected:
        digest.update(str(path.relative_to(root)).encode());digest.update(path.read_bytes())
    return {'solution_version':version,'fusion_algorithm':fusion,'accelerations_fused':fusion=='contact_aided_riekf',
            'sensor_algorithm':EXPECTED_ALGORITHM if EXPECTED_ALGORITHM in source else 'legacy_or_unknown',
            'independent_height': 'estimateSupportHeight(' in source,
            'acceleration_processing': 'processAcceleration(' in source,
            'gravity_calibration_capability':gravity_header.exists() and 'StationaryGravity' in source,
            'supported_height_fusion':fusion_source.exists() and '/t4/body_height' in fusion_source.read_text(),
            'source_sha256':digest.hexdigest(),'probe_schema':'t4_live_v4_acceleration'}


def compatible_identity(identity):
    # Gate on capabilities, not an exact patch version: future compatible
    # _dorab images can replace this one without editing the host checker.
    return (identity.get('sensor_algorithm')==EXPECTED_ALGORITHM and
            identity.get('independent_height') is True and
            identity.get('acceleration_processing') is True and
            identity.get('fusion_algorithm') in ('robot_localization_ekf','contact_aided_riekf') and
            (identity.get('fusion_algorithm')!='contact_aided_riekf' or identity.get('accelerations_fused') is True))


if __name__=='__main__':
    parser=argparse.ArgumentParser(description=__doc__)
    parser.add_argument('--root',default='/opt/solution')
    parser.add_argument('--verify',action='store_true')
    args=parser.parse_args()
    identity=read_identity(args.root)
    print(json.dumps(identity,ensure_ascii=False,indent=2))
    if args.verify and not compatible_identity(identity):
        raise SystemExit(2)
