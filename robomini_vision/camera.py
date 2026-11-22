"""OpenCV camera/file to ROS Image + CameraInfo, using measured intrinsics."""
import argparse
from pathlib import Path
import time
import cv2
import yaml
import rclpy
from rclpy.node import Node
from rclpy.qos import qos_profile_sensor_data
from sensor_msgs.msg import Image,CameraInfo
from cv_bridge import CvBridge


class Camera(Node):
    def __init__(self,args):
        super().__init__('real_camera')
        source=int(args.source) if args.source.isdecimal() else args.source
        self.capture=cv2.VideoCapture(source)
        if not self.capture.isOpened():raise RuntimeError('Cannot open camera/video source')
        self.cal=yaml.safe_load(Path(args.calibration).read_text())
        self.capture.set(cv2.CAP_PROP_FRAME_WIDTH,self.cal['image_width'])
        self.capture.set(cv2.CAP_PROP_FRAME_HEIGHT,self.cal['image_height'])
        self.capture.set(cv2.CAP_PROP_FPS,args.fps)
        if args.exposure is not None:
            self.capture.set(cv2.CAP_PROP_AUTO_EXPOSURE,.25)
            self.capture.set(cv2.CAP_PROP_EXPOSURE,args.exposure)
        self.bridge=CvBridge()
        self.images=self.create_publisher(Image,'/camera/image_raw',qos_profile_sensor_data)
        self.infos=self.create_publisher(CameraInfo,'/camera/camera_info',qos_profile_sensor_data)
        self.create_timer(1/args.fps,self.tick)
        self.frame_count=0;self.started=time.monotonic()

    def tick(self):
        ok,frame=self.capture.read()
        if not ok:
            raise RuntimeError('Camera disconnected or video ended')
        h,w=frame.shape[:2]
        if (w,h)!=(self.cal['image_width'],self.cal['image_height']):
            raise RuntimeError('Frame size differs from calibration; recalibrate at this resolution')
        m=self.bridge.cv2_to_imgmsg(frame,'bgr8')
        # Acquisition-completion timestamp; measure exposure/USB delay separately.
        m.header.stamp=self.get_clock().now().to_msg();m.header.frame_id='camera_optical'
        info=CameraInfo();info.header=m.header;info.width=w;info.height=h
        info.distortion_model='plumb_bob';info.k=self.cal['camera_matrix']['data'];info.d=self.cal['distortion_coefficients']['data']
        info.r=[1.,0.,0.,0.,1.,0.,0.,0.,1.]
        k=info.k;info.p=[k[0],k[1],k[2],0.,k[3],k[4],k[5],0.,k[6],k[7],k[8],0.]
        self.infos.publish(info);self.images.publish(m);self.frame_count+=1


def main():
    p=argparse.ArgumentParser()
    p.add_argument('--source',default='0',help='Linux camera index, /dev/videoX or video file')
    p.add_argument('--calibration',required=True)
    p.add_argument('--fps',type=float,default=60.)
    p.add_argument('--exposure',type=float)
    args=p.parse_args()
    if not 1<=args.fps<=240:p.error('fps must be 1..240')
    rclpy.init(args=[]);node=Camera(args)
    try:rclpy.spin(node)
    except KeyboardInterrupt:pass
    finally:
        node.capture.release();node.destroy_node()
        if rclpy.ok():rclpy.shutdown()


if __name__=='__main__':main()
