import json
from functools import partial

import cv2
import rclpy
from cv_bridge import CvBridge, CvBridgeError
from rclpy.node import Node
from rclpy.qos import DurabilityPolicy, QoSProfile, ReliabilityPolicy
from sensor_msgs.msg import Image
from std_msgs.msg import String


class ArucoDetector(Node):
    def __init__(self):
        super().__init__('aruco_detector')

        self.bridge = CvBridge()

        self.dictionary = cv2.aruco.Dictionary_get(
            cv2.aruco.DICT_4X4_50
        )

        self.detector_params = cv2.aruco.DetectorParameters_create()

        camera_qos = QoSProfile(
            depth=5,
            reliability=ReliabilityPolicy.RELIABLE,
            durability=DurabilityPolicy.VOLATILE,
        )

        self.publisher = self.create_publisher(
            String,
            '/aruco/detections',
            10,
        )

        camera_topics = [
            '/camera/image_raw',
            '/camera_chin/image_raw',
            '/camera_left/image_raw',
            '/camera_right/image_raw',
            '/camera_rearDown/image_raw',
        ]

        self.camera_subscriptions = []

        for topic in camera_topics:
            subscription = self.create_subscription(
                Image,
                topic,
                partial(self.image_callback, camera_topic=topic),
                camera_qos,
            )
            self.camera_subscriptions.append(subscription)

        self.get_logger().info(
            f'ArUco detector started: {len(camera_topics)} cameras '
            '-> /aruco/detections'
        )

    def image_callback(self, msg, camera_topic):
        try:
            frame = self.bridge.imgmsg_to_cv2(
                msg,
                desired_encoding='bgr8',
            )
        except CvBridgeError as exc:
            self.get_logger().error(
                f'Image conversion failed for {camera_topic}: {exc}'
            )
            return

        gray = cv2.cvtColor(frame, cv2.COLOR_BGR2GRAY)
        detected_ids = set()

        for scale in (1, 2):
            if scale == 1:
                image_to_detect = gray
            else:
                image_to_detect = cv2.resize(
                    gray,
                    None,
                    fx=scale,
                    fy=scale,
                    interpolation=cv2.INTER_CUBIC,
                )

            corners, ids, rejected = cv2.aruco.detectMarkers(
                image_to_detect,
                self.dictionary,
                parameters=self.detector_params,
            )

            if ids is not None:
                detected_ids.update(
                    int(marker_id) for marker_id in ids.flatten()
                )

        if detected_ids:
            output = String()
            output.data = json.dumps({
                'ids': sorted(detected_ids),
            })
            self.publisher.publish(output)


def main(args=None):
    rclpy.init(args=args)
    node = ArucoDetector()

    try:
        rclpy.spin(node)
    except KeyboardInterrupt:
        pass
    finally:
        node.destroy_node()

        if rclpy.ok():
            rclpy.shutdown()


if __name__ == '__main__':
    main()
