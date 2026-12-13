"""ROS 2 vision controller. Inputs are camera, camera calibration and gimbal feedback.

No /rune, /score or simulator target truth is consumed by this controller.
"""
from collections import deque
from functools import lru_cache
from pathlib import Path
import json
import math
import time
import bisect
import cv2
import numpy as np
import rclpy
import yaml
from ament_index_python.packages import get_package_share_directory
from cv_bridge import CvBridge
from geometry_msgs.msg import PoseStamped
from PIL import Image as PILImage, ImageDraw, ImageFont
from rclpy.executors import ExternalShutdownException
from rclpy.node import Node
from rclpy._rclpy_pybind11 import RCLError
from rclpy.qos import qos_profile_sensor_data
from scipy.spatial.transform import Rotation
from sensor_msgs.msg import CameraInfo, Image
from std_msgs.msg import String
from robomini_interfaces.msg import GimbalToVision, VisionToGimbal
from .core import LampDetector, Geometry, PhaseTracker, intercept, imu_angles
from .locking import controller_lock


@lru_cache(maxsize=4)
def state_label(state):
    font_path = '/usr/share/fonts/opentype/noto/NotoSansCJK-Regular.ttc'
    try:
        font = ImageFont.truetype(font_path, 19)
        text = '待激活' if state == 'pending' else '已激活'
    except OSError:
        font = ImageFont.load_default()
        text = state.upper()
    canvas = PILImage.new('RGB', (94, 29), (20, 20, 20))
    ImageDraw.Draw(canvas).text((4, 0), text, font=font, fill=(0, 220, 255) if state == 'pending' else (80, 240, 100))
    return np.asarray(canvas)[:, :, ::-1].copy()


class VisionNode(Node):
    def __init__(self):
        super().__init__('robomini_vision')
        default = str(Path(get_package_share_directory('robomini_vision')) / 'config/simulation.yaml')
        self.declare_parameter('geometry_config', default)
        self.declare_parameter('auto_fire', False)
        self.declare_parameter('display', False)
        self.config = yaml.safe_load(Path(self.get_parameter('geometry_config').value).read_text())
        self.geometry = Geometry(self.config)
        self.detector = LampDetector(self.config['side'])
        self.tracker = PhaseTracker()
        self.bridge = CvBridge()
        self.matrix = self.distortion = None
        self.feedback = None
        self.current_angles = (0., 0.)
        self.history = deque(maxlen=600)
        self.latest = None
        self.good_frames = 0
        self.last_fire = -100.
        self.last_image = -100.
        self.last_command = {}
        self.started = time.monotonic()
        self.frames = 0
        self.command_pub = self.create_publisher(VisionToGimbal, '/vision_to_gimbal', 10)
        self.debug_pub = self.create_publisher(Image, '/vision/debug_image', qos_profile_sensor_data)
        self.status_pub = self.create_publisher(String, '/vision/status', 10)
        self.pose_pub = self.create_publisher(PoseStamped, '/vision/target_pose', 10)
        self.create_subscription(Image, '/camera/image_raw', self.image, qos_profile_sensor_data)
        self.create_subscription(CameraInfo, '/camera/camera_info', self.calibration, qos_profile_sensor_data)
        self.create_subscription(GimbalToVision, '/gimbal_to_vision', self.gimbal, 30)
        self.create_timer(.02, self.control)
        self.get_logger().info('Vision controller started; automatic firing is an explicit parameter. Image-based inputs only.')

    def now(self):
        return self.get_clock().now().nanoseconds * 1e-9

    def calibration(self, message):
        self.matrix = np.asarray(message.k, dtype=float).reshape(3, 3)
        self.distortion = np.asarray(message.d, dtype=float)
        if not len(self.distortion):
            self.distortion = np.zeros(5)

    def gimbal(self, message):
        self.feedback = message
        angles=imu_angles(message.q,self.geometry.base_yaw,self.config.get('imu_world_yaw_offset',0.))
        yaw,pitch=angles if angles is not None else (float(message.yaw),float(message.pitch))
        self.current_angles = yaw, pitch
        self.history.append((self.now(), yaw, pitch))

    def feedback_at(self, stamp):
        if not self.history:
            return None
        # The feedback interface has no header; arrival times are captured on /clock.
        history = list(self.history)
        index = bisect.bisect_left([entry[0] for entry in history], stamp)
        if index == 0:
            return history[0][1:]
        if index == len(history):
            return history[-1][1:]
        before, after = history[index-1], history[index]
        fraction = (stamp-before[0]) / max(after[0]-before[0], 1e-6)
        return (before[1] + fraction*math.atan2(math.sin(after[1]-before[1]), math.cos(after[1]-before[1])),
                before[2] + fraction*(after[2]-before[2]))

    def image(self, message):
        processing_start=time.perf_counter()
        stamp = message.header.stamp.sec + message.header.stamp.nanosec * 1e-9
        if self.matrix is None or self.feedback is None or stamp <= self.last_image:
            if stamp < self.last_image - .2:
                self.tracker = PhaseTracker()
                self.last_fire = -100.
                self.last_image = -100.
            return
        angles = self.feedback_at(stamp)
        if angles is None:
            return
        frame = self.bridge.imgmsg_to_cv2(message, desired_encoding='bgr8')
        detections, _ = self.detector.detect(frame)
        pending = [item for item in detections if item.state == 'pending']
        target = None
        self.latest = None
        summaries = []
        camera_position, camera_rotation = self.geometry.camera_pose(*angles)
        for item in detections:
            projected = self.geometry.position(item, self.matrix, self.distortion, *angles)
            summary = dict(state=item.state, center=item.center.tolist(), confidence=item.confidence)
            if projected is not None:
                summary['position_world'] = projected[0].tolist()
            summaries.append(summary)
            color = (0, 220, 255) if item.state == 'pending' else (80, 230, 80)
            for bar in item.bars:
                cv2.polylines(frame, [bar['box'].astype(np.int32)], True, color, 1)
            x, y = item.center.astype(int)
            cv2.circle(frame, (x, y), 6, color, 2)
            label = state_label(item.state)
            lx, ly = max(0, min(frame.shape[1]-label.shape[1], x+10)), max(0, min(frame.shape[0]-label.shape[0], y+8))
            frame[ly:ly+label.shape[0], lx:lx+label.shape[1]] = label
            if len(pending) != 1 or item.state != 'pending' or projected is None:
                continue
            solved = self.geometry.pnp(item, self.matrix, self.distortion)
            if solved is None:
                continue
            translation, rvec, reprojection = solved
            world = camera_position + camera_rotation @ translation
            if abs(world[1] - self.geometry.hub[1]) > .22:
                continue
            position, theta = projected
            # Planar PnP can return a numerically plausible but unstable depth.
            # Cross-check it against the separately calibrated wheel plane.
            if np.linalg.norm(world-position) > self.config.get('maximum_pnp_disagreement', .10):
                continue
            self.tracker.add(stamp, theta)
            self.latest = (stamp, theta)
            target = dict(pnp_camera=translation.tolist(), pnp_world=world.tolist(), pnp_rvec=rvec.tolist(),
                          reprojection_error=reprojection, position_world=position.tolist(), theta=theta,
                          confidence=item.confidence, center=item.center.tolist())
            pose = PoseStamped()
            pose.header = message.header
            pose.header.frame_id = 'world'
            pose.pose.position.x, pose.pose.position.y, pose.pose.position.z = map(float, world)
            object_rotation = camera_rotation @ cv2.Rodrigues(rvec)[0]
            q = Rotation.from_matrix(object_rotation).as_quat()
            pose.pose.orientation.x, pose.pose.orientation.y, pose.pose.orientation.z, pose.pose.orientation.w = map(float, q)
            self.pose_pub.publish(pose)
            cv2.putText(frame, f'PnP range {np.linalg.norm(translation):.3f}m error {reprojection:.2f}px',
                        (max(0, x-120), max(65, y-45)), cv2.FONT_HERSHEY_SIMPLEX, .5, color, 1, cv2.LINE_AA)
        self.good_frames = min(self.good_frames+1, 50) if target else 0
        self.last_image = stamp
        self.frames += 1
        status = dict(stamp=stamp, detections=summaries, target=target,
                      camera_pose_angles=list(angles), motion_velocity=self.tracker.velocity,
                      motion_acceleration=self.tracker.acceleration, motion_residual=self.tracker.residual if math.isfinite(self.tracker.residual) else None,
                      command=self.last_command, processed_frames=self.frames)
        status['processing_ms']=(time.perf_counter()-processing_start)*1000
        self.status_pub.publish(String(data=json.dumps(status)))
        cv2.rectangle(frame, (0, 0), (frame.shape[1], 54), (20, 20, 20), -1)
        cv2.putText(frame, f'ROBOMINI VISION | image t={stamp:.3f}s | pending={len(pending)} active={sum(d.state == "active" for d in detections)}',
                    (12, 22), cv2.FONT_HERSHEY_SIMPLEX, .57, (235, 235, 235), 1, cv2.LINE_AA)
        auto = self.get_parameter('auto_fire').value
        cv2.putText(frame, f'AUTO FIRE={auto}  yaw={self.last_command.get("yaw", 0):+.3f} pitch={self.last_command.get("pitch", 0):+.3f}  omega={self.tracker.velocity:+.2f}rad/s',
                    (12, 45), cv2.FONT_HERSHEY_SIMPLEX, .53, (0, 210, 255), 1, cv2.LINE_AA)
        cv2.putText(frame, f'dYaw={self.last_command.get("delta_yaw",0):+.3f}rad dPitch={self.last_command.get("delta_pitch",0):+.3f}rad',
                    (810,45),cv2.FONT_HERSHEY_SIMPLEX,.48,(0,210,255),1,cv2.LINE_AA)
        debug = self.bridge.cv2_to_imgmsg(frame, encoding='bgr8')
        debug.header = message.header
        self.debug_pub.publish(debug)
        if self.get_parameter('display').value:
            cv2.imshow('ROBOMINI vision', frame)
            cv2.waitKey(1)

    def control(self):
        if self.feedback is None:
            return
        now = self.now()
        message = VisionToGimbal()
        if not self.config.get('calibrated', False):
            self.command_pub.publish(message)
            return
        message.mode, message.yaw, message.pitch = 1, 0., .2
        if self.latest is not None:
            observed_t, theta = self.latest
            age = now - observed_t
            if 0 <= age < self.config['maximum_image_age']:
                planned = intercept(self.geometry, self.tracker, theta, observed_t, now, self.feedback.bullet_speed, self.config['controller_latency'])
                if planned is not None:
                    (yaw, pitch, flight), point, _ = planned
                    message.yaw, message.pitch = yaw, pitch
                    future = intercept(self.geometry, self.tracker, theta, observed_t, now+.01, self.feedback.bullet_speed, self.config['controller_latency'])
                    if future:
                        message.yaw_vel = float(np.clip((future[0][0]-yaw)/.01, -3, 3))
                        message.pitch_vel = float(np.clip((future[0][1]-pitch)/.01, -3, 3))
                    aligned = max(abs(yaw-self.current_angles[0]), abs(pitch-self.current_angles[1])) < self.config['alignment_tolerance']
                    if self.get_parameter('auto_fire').value and aligned and self.tracker.ready and self.good_frames >= 4 and now - self.last_fire > self.config['fire_interval']:
                        message.mode = 2
                        self.last_fire = now
        self.last_command = dict(yaw=message.yaw, pitch=message.pitch, yaw_vel=message.yaw_vel,
                                 pitch_vel=message.pitch_vel, delta_yaw=message.yaw-self.current_angles[0],
                                 delta_pitch=message.pitch-self.current_angles[1], fire=message.mode == 2, stamp=now)
        self.command_pub.publish(message)


def main():
    lock=controller_lock()
    rclpy.init()
    node = VisionNode()
    try:
        rclpy.spin(node)
    except (KeyboardInterrupt, ExternalShutdownException):
        pass
    except RCLError:
        if rclpy.ok():
            raise
    finally:
        if rclpy.ok():
            node.command_pub.publish(VisionToGimbal())
        cv2.destroyAllWindows()
        node.destroy_node()
        if rclpy.ok():
            rclpy.shutdown()
        lock.close()
