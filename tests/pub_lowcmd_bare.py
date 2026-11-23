#!/usr/bin/env python3
import sys, time, math
import rclpy
from unitree_go.msg import LowCmd

Q_START = [-0.1, 0.8, -1.5] * 4

def build(q, dq=0.0, kp=30.0, kd=0.5, tau=0.0, mode=0x0A):
    m = LowCmd()
    for i in range(12):
        m.motor_cmd[i].mode = mode
        m.motor_cmd[i].q = float(q[i] if hasattr(q, '__len__') else q)
        m.motor_cmd[i].dq = float(dq)
        m.motor_cmd[i].kp = float(kp)
        m.motor_cmd[i].kd = float(kd)
        m.motor_cmd[i].tau = float(tau)
    return m

def main():
    rclpy.init()
    n = rclpy.create_node('t2_test_pub')
    p = n.create_publisher(LowCmd, '/lowcmd_bare', 10)
    time.sleep(0.5)
    mode = sys.argv[1]

    if mode == 'safe':
        p.publish(build(Q_START))
        n.get_logger().info('safe sent')
    elif mode == 'step':
        q = list(Q_START)
        for k in range(10):
            q = [v + math.radians(5.0) for v in q]
            p.publish(build(q))
            n.get_logger().info(f'step {k} q0={q[0]:.4f}')
            time.sleep(0.2)
    elif mode == 'over':
        p.publish(build([10.0] * 12))
        n.get_logger().info('over sent')
    elif mode == 'kkt':
        p.publish(build(Q_START, kp=1e6, kd=1e6, tau=1e6))
        n.get_logger().info('kkt sent')
    elif mode == 'nan':
        m = build(Q_START); m.motor_cmd[3].q = float('nan')
        p.publish(m)
        n.get_logger().info('nan sent')
    elif mode == 'burst':
        for _ in range(10):
            p.publish(build(Q_START)); time.sleep(0.05)
        n.get_logger().info('burst done, silent now')
        time.sleep(10.0)
    rclpy.shutdown()

if __name__ == '__main__':
    main()
