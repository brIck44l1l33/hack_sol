#!/usr/bin/env python3
"""Add timestamped startup logs to controller 0.2 without changing its control law."""
import argparse
from pathlib import Path


def instrument(text):
    if 'T3 startup trace v1' in text:
        return text
    changes = [
        (
            "        self.state = state\n        self.state_received_at = self.now_s()",
            "        first_state = self.state_received_at is None or self.state_received_at <= 0\n"
            "        self.state = state\n"
            "        self.state_received_at = self.now_s()\n"
            "        if first_state:\n"
            "            self.get_logger().info(\n"
            "                f'T3 state received: sim_time_s={self.state_received_at:.9f}')",
        ),
        (
            "        self.command = values\n        self.command_received_at = self.now_s()",
            "        command_changed = not np.array_equal(values, self.command)\n"
            "        self.command = values\n"
            "        self.command_received_at = self.now_s()\n"
            "        if command_changed or not getattr(self, '_t3_command_trace_logged', False):\n"
            "            self.get_logger().info(\n"
            "                f'T3 command received: sim_time_s={self.command_received_at:.9f}; '\n"
            "                f'vx={float(values[0]):.6f}; vy={float(values[1]):.6f}; '\n"
            "                f'wz={float(values[2]):.6f}')\n"
            "            self._t3_command_trace_logged = self.command_received_at > 0",
        ),
        (
            "            self.get_logger().info(f'Controller phase: {self.controller.phase}')",
            "            # T3 startup trace v1: time is from the controller's ROS clock.\n"
            "            self.get_logger().info(\n"
            "                f'Controller phase: {self.controller.phase}; sim_time_s={now:.9f}; '\n"
            "                f'controller_elapsed_s={now - self.controller.started_at:.9f}')",
        ),
    ]
    for old, new in changes:
        if text.count(old) != 1:
            raise ValueError('Controller differs from version 0.2: expected log insertion point not found')
        text = text.replace(old, new, 1)
    compile(text, 'controller_node.py', 'exec')
    return text


def main():
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument('controller', type=Path)
    args = parser.parse_args()
    original = args.controller.read_text(encoding='utf-8')
    updated = instrument(original)
    if updated == original:
        print('Startup trace already enabled')
        return
    backup = args.controller.with_name(args.controller.name + '.before_t3_trace')
    if not backup.exists():
        backup.write_text(original, encoding='utf-8')
    args.controller.write_text(updated, encoding='utf-8')
    print(f'Enabled timestamped startup logs in {args.controller}. Rebuild the image.')


if __name__ == '__main__':
    main()
