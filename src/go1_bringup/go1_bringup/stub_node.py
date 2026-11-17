"""Узел-заглушка для T1.

Держит процесс живым (запускатель считает падение контейнера ошибкой) и
пишет в лог, видит ли он симулятор: приход /clock и появление ожидаемых топиков.
Заменяется реальными узлами пакетов по мере готовности заданий.
"""
import rclpy
from rclpy.clock import Clock as SystemClock
from rclpy.executors import ExternalShutdownException
from rclpy.node import Node
from rclpy.qos import qos_profile_sensor_data
from rosgraph_msgs.msg import Clock


class StubNode(Node):
    def __init__(self):
        super().__init__('stub_node')
        self.declare_parameter('task', 'unknown')
        self.declare_parameter('expect_topics', [''])
        self.task = self.get_parameter('task').value
        self.expected = [t for t in self.get_parameter('expect_topics').value if t]
        self.seen = set()
        self.clock_seen = False
        self._ok = False
        self.create_subscription(Clock, '/clock', self._on_clock, qos_profile_sensor_data)
        self.create_timer(2.0, self._check_topics, clock=SystemClock())  # по wall time: работает и без /clock
        self.get_logger().info(f'[{self.task}] stub started, waiting for /clock and {self.expected}')

    def _on_clock(self, msg):
        if not self.clock_seen:
            self.clock_seen = True
            self.get_logger().info(f'[{self.task}] /clock received: sim time {msg.clock.sec}.{msg.clock.nanosec:09d}')

    def _check_topics(self):
        available = {name for name, _ in self.get_topic_names_and_types()}
        for topic in self.expected:
            if topic in available and topic not in self.seen:
                self.seen.add(topic)
                self.get_logger().info(f'[{self.task}] topic visible: {topic}')
        missing = [t for t in self.expected if t not in self.seen]
        if not missing and self.clock_seen and not self._ok:
            self._ok = True
            self.get_logger().info(f'[{self.task}] OK: simulator is visible over ROS 2')


def main():
    rclpy.init()
    node = StubNode()
    try:
        rclpy.spin(node)
    except (KeyboardInterrupt, ExternalShutdownException):
        pass
    finally:
        node.destroy_node()
        if rclpy.ok():
            rclpy.shutdown()


if __name__ == '__main__':
    main()
