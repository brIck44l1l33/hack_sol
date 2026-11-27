"""Exercise imported callbacks with ROS/OpenCV doubles; no simulation required."""
import importlib.util
import json
from pathlib import Path
import sys
import types
import unittest
from unittest.mock import Mock, patch
import numpy as np

SOURCE = Path(__file__).resolve().parents[1] / 'src/go1_aruco/go1_aruco/detector_node.py'


class ArucoMergeTests(unittest.TestCase):
    def setUp(self):
        names = ['cv2', 'rclpy', 'rclpy.node', 'rclpy.qos', 'cv_bridge',
                 'sensor_msgs', 'sensor_msgs.msg', 'std_msgs', 'std_msgs.msg']
        self.mods = {name: types.ModuleType(name) for name in names}
        self.cv = self.mods['cv2']
        self.cv.aruco = Mock()
        self.cv.COLOR_BGR2GRAY = 6
        self.cv.INTER_CUBIC = 2
        self.cv.cvtColor = Mock(return_value=np.zeros((10, 10), dtype=np.uint8))
        self.cv.resize = Mock(return_value=np.zeros((20, 20), dtype=np.uint8))
        self.mods['rclpy.node'].Node = object
        qos = self.mods['rclpy.qos']
        qos.QoSProfile = lambda **kw: types.SimpleNamespace(**kw)
        qos.ReliabilityPolicy = types.SimpleNamespace(RELIABLE='reliable')
        qos.DurabilityPolicy = types.SimpleNamespace(VOLATILE='volatile')
        self.mods['cv_bridge'].CvBridge = Mock
        self.mods['cv_bridge'].CvBridgeError = type('CvBridgeError', (Exception,), {})
        self.mods['sensor_msgs.msg'].Image = object
        self.mods['std_msgs.msg'].String = types.SimpleNamespace
        with patch.dict(sys.modules, self.mods):
            spec = importlib.util.spec_from_file_location('imported_aruco', SOURCE)
            self.module = importlib.util.module_from_spec(spec)
            spec.loader.exec_module(self.module)
        self.node = self.module.ArucoDetector.__new__(self.module.ArucoDetector)
        self.node.bridge = Mock()
        self.node.dictionary = object()
        self.node.detector_params = object()
        self.node.publisher = Mock()
        self.node.get_logger = Mock(return_value=Mock())

    def detect(self, first, second):
        def result(ids):
            return ([], None if ids is None else np.array(ids).reshape(-1, 1), [])
        self.cv.aruco.detectMarkers.side_effect = [result(first), result(second)]
        self.node.image_callback(object(), '/camera/image_raw')

    def test_two_scales_merge_only_current_frame_ids(self):
        self.detect([7, 3], [7, 12])
        payload = self.node.publisher.publish.call_args.args[0].data
        self.assertEqual(json.loads(payload), {'ids': [3, 7, 12]})
        self.assertEqual(self.cv.aruco.detectMarkers.call_count, 2)
        self.assertEqual(self.node.bridge.imgmsg_to_cv2.call_args.kwargs, {'desired_encoding': 'bgr8'})

    def test_next_frame_does_not_republish_history(self):
        self.detect([3], None)
        self.detect([7], [7])
        self.assertEqual(json.loads(self.node.publisher.publish.call_args.args[0].data), {'ids': [7]})

    def test_blank_frame_has_no_publication(self):
        self.detect(None, None)
        self.node.publisher.publish.assert_not_called()

    def test_conversion_error_does_not_publish(self):
        self.node.bridge.imgmsg_to_cv2.side_effect = self.mods['cv_bridge'].CvBridgeError('bad image')
        self.node.image_callback(object(), '/camera/image_raw')
        self.node.publisher.publish.assert_not_called()
        self.cv.aruco.detectMarkers.assert_not_called()

    def test_init_subscribes_to_five_cameras_with_reliable_qos(self):
        class FakeNode:
            def __init__(self, *args): pass
            create_publisher = Mock(return_value=Mock())
            create_subscription = Mock()
            get_logger = Mock(return_value=Mock())
        class TestDetector(self.module.ArucoDetector, FakeNode): pass
        # Original Node is object; FakeNode supplies ROS methods and constructor.
        node = TestDetector()
        calls = node.create_subscription.call_args_list
        self.assertEqual([c.args[1] for c in calls], [p + '/image_raw' for p in
            ['/camera', '/camera_chin', '/camera_left', '/camera_right', '/camera_rearDown']])
        self.assertTrue(all(c.args[3].reliability == 'reliable' and c.args[3].depth == 5 for c in calls))


if __name__ == '__main__':
    unittest.main()
