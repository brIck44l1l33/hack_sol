#!/usr/bin/env python3
"""Verify mj_fwdPosition and mj_forward produce identical contact data.

Runs CollisionChecker._set_q (mj_fwdPosition) against a reference set_q
that uses mj_forward, over neutral pose, a known-collision pose, and
random poses. Compares (geom1, geom2, round(dist, 6)) for all contacts.

Expected: EXIT 0, "OVERALL: PASS".
"""
import sys
import numpy as np
import mujoco

sys.path.insert(0, '/opt/solution/install/lib/python3.10/site-packages')
from go1_safety.collision_checker import CollisionChecker

MODEL = '/opt/solution/install/share/go1_safety/models/scene.xml'
CSV = '/opt/solution/install/share/go1_safety/models/t2_collision_pairs.csv'

Q_MIN = [-0.863, -0.686, -2.818] * 4
Q_MAX = [ 0.863,  4.501, -0.888] * 4


def contacts_tuple(data):
    return [
        (int(data.contact[c].geom1),
         int(data.contact[c].geom2),
         round(float(data.contact[c].dist), 6))
        for c in range(data.ncon)
    ]


def set_q_ref(cc, data_ref, q12):
    """Same as cc._set_q but calls mj_forward."""
    base = cc.base_qpos
    data_ref.qpos[base:base + 3] = (0.0, 0.0, 2.0)
    data_ref.qpos[base + 3:base + 7] = (1.0, 0.0, 0.0, 0.0)
    for k, adr in enumerate(cc.joint_qpos):
        data_ref.qpos[adr] = q12[k]
    mujoco.mj_forward(cc.model, data_ref)


def compare(cc, data_ref, q12, label):
    cc._set_q(q12)                       # mj_fwdPosition path
    c_new = contacts_tuple(cc.data)

    set_q_ref(cc, data_ref, q12)         # mj_forward path
    c_ref = contacts_tuple(data_ref)

    # Одинаковые контакты могут прийти в разном порядке; сравниваем как множества.
    if set(c_new) != set(c_ref):
        only_new = set(c_new) - set(c_ref)
        only_ref = set(c_ref) - set(c_new)
        print(f'DIFF at {label}: ncon_new={len(c_new)}, ncon_ref={len(c_ref)}')
        print(f'  only in mj_fwdPosition: {only_new}')
        print(f'  only in mj_forward:     {only_ref}')
        return False

    # Дополнительно: bool-результат check_config по внутренней логике.
    cc._set_q(q12)
    ok_new = True
    for c in range(cc.data.ncon):
        con = cc.data.contact[c]
        g1, g2 = int(con.geom1), int(con.geom2)
        key = (min(g1, g2), max(g1, g2))
        if key in cc.pairs and con.dist < -cc.threshold:
            ok_new = False
            break

    set_q_ref(cc, data_ref, q12)
    ok_ref = True
    for c in range(data_ref.ncon):
        con = data_ref.contact[c]
        g1, g2 = int(con.geom1), int(con.geom2)
        key = (min(g1, g2), max(g1, g2))
        if key in cc.pairs and con.dist < -cc.threshold:
            ok_ref = False
            break

    if ok_new != ok_ref:
        print(f'DIFF in check_config at {label}: new={ok_new}, ref={ok_ref}')
        return False

    return True


def main():
    cc = CollisionChecker(MODEL, CSV)
    data_ref = mujoco.MjData(cc.model)

    all_ok = True

    # 1) нейтральная поза
    all_ok &= compare(cc, data_ref, [0.0] * 12, 'neutral')

    # 2) известная коллизионная поза (из coll_test.py)
    q_coll = [
         0.86, 0.0, -2.818,
        -0.86, 0.0, -2.818,
         0.0,  0.8, -1.5,
         0.0,  0.8, -1.5,
    ]
    ok_coll = compare(cc, data_ref, q_coll, 'collision_pose')
    all_ok &= ok_coll
    if not ok_coll:
        print('WARN: collision pose comparison failed')

    # 3) 200 случайных в пределах
    rng = np.random.default_rng(42)
    n_diff = 0
    for i in range(200):
        q = [rng.uniform(Q_MIN[k], Q_MAX[k]) for k in range(12)]
        if not compare(cc, data_ref, q, f'random_{i}'):
            n_diff += 1
    print(f'Random: {n_diff} diffs out of 200')

    if all_ok and n_diff == 0:
        print('OVERALL: PASS')
        return 0
    print('OVERALL: FAIL')
    return 1


if __name__ == '__main__':
    sys.exit(main())
