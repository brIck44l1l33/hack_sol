"""SmoothPath adapter: changes path geometry only; never publishes velocities."""
import json
import time
from pathlib import Path
import yaml
import rclpy
from rclpy.node import Node
from rclpy.action import ActionServer,GoalResponse,CancelResponse
from rclpy.callback_groups import ReentrantCallbackGroup
from rclpy.executors import MultiThreadedExecutor
from rclpy.qos import qos_profile_sensor_data,QoSProfile,DurabilityPolicy,ReliabilityPolicy
from nav_msgs.msg import Path as RosPath,OccupancyGrid
from nav2_msgs.action import SmoothPath
from std_msgs.msg import String
from ament_index_python.packages import get_package_share_directory
from .route_geometry import effective_body_size
from .turn_centerline import refine_path_message


class TurnPathServer(Node):
    def __init__(self):
        super().__init__('go1_t5_turn_path')
        self.map=None;self.map_stamp=None
        share=Path(get_package_share_directory('go1_navigation'))
        nav=yaml.safe_load((share/'config/nav2.yaml').read_text())['t5_nav']
        mission=yaml.safe_load((share/'config/mission.yaml').read_text())['go1_t5_mission']['ros__parameters']
        self.half=effective_body_size(nav,float(mission['recovery_half_length_m']),float(mission['recovery_half_width_m']))
        self.group=ReentrantCallbackGroup()
        self.create_subscription(OccupancyGrid,'/map',self.on_map,qos_profile_sensor_data,callback_group=self.group)
        latched=QoSProfile(depth=1,durability=DurabilityPolicy.TRANSIENT_LOCAL,
                           reliability=ReliabilityPolicy.RELIABLE)
        self.path_pub=self.create_publisher(RosPath,'/t5_nav/plan',latched)
        self.status_pub=self.create_publisher(String,'/t5/turn_path_status',10)
        self.server=ActionServer(self,SmoothPath,'/t5_nav/center_turn_path',
            execute_callback=self.execute,callback_group=self.group,
            goal_callback=lambda request:GoalResponse.ACCEPT,
            cancel_callback=lambda handle:CancelResponse.ACCEPT)

    def on_map(self,msg):
        self.map=msg;self.map_stamp=self.get_clock().now().nanoseconds*1e-9

    def execute(self,handle):
        start=time.monotonic();request=handle.request;result=SmoothPath.Result()
        duration=request.max_smoothing_duration.sec+request.max_smoothing_duration.nanosec*1e-9
        budget=min(.5,duration) if duration>0 else .5
        now=self.get_clock().now().nanoseconds*1e-9
        observed=self.map if self.map_stamp is not None and 0<=now-self.map_stamp<=5. else None
        try:
            path,status=refine_path_message(request.path,observed,self.half,budget,
                                           lambda:handle.is_cancel_requested)
        except (ValueError,TypeError,IndexError,OverflowError) as exc:
            # Refinement is optional: keep the baseline path on malformed input.
            path=request.path;status={'state':'unchanged','reason':'invalid_map_or_path','detail':str(exc)}
        if handle.is_cancel_requested:
            handle.canceled();return result
        if path is None:
            handle.abort();return result
        result.path=path;elapsed=time.monotonic()-start
        result.smoothing_duration.sec=int(elapsed)
        result.smoothing_duration.nanosec=int((elapsed-int(elapsed))*1e9)
        result.was_completed=True
        self.path_pub.publish(path)
        msg=String();msg.data=json.dumps({**status,'wall_duration_s':elapsed},allow_nan=False)
        self.status_pub.publish(msg)
        handle.succeed();return result


def main():
    rclpy.init();node=TurnPathServer();executor=MultiThreadedExecutor(num_threads=2)
    executor.add_node(node)
    try:executor.spin()
    except KeyboardInterrupt:pass
    finally:
        executor.shutdown();node.destroy_node()
        if rclpy.ok():rclpy.shutdown()
