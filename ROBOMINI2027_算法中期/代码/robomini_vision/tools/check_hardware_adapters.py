"""Camera VIDEO replay + pseudo-terminal ROS adapter integration, no hardware.

Use a separate ROS_DOMAIN_ID from a running simulator.
"""
from argparse import Namespace
import json
import os
from pathlib import Path
import pty
import time
import cv2
import rclpy
from robomini_interfaces.msg import VisionToGimbal,GimbalToVision
from robomini_vision.serial_bridge import SerialBridge
from robomini_vision.camera import Camera
from robomini_vision.protocol import *
from sensor_msgs.msg import Image,CameraInfo
from rclpy.qos import qos_profile_sensor_data


def main():
    import argparse
    p=argparse.ArgumentParser();p.add_argument('--video',required=True);p.add_argument('--calibration',required=True);a=p.parse_args()
    rclpy.init(args=[])
    master,slave=pty.openpty();os.set_blocking(master,False)
    bridge=SerialBridge(Namespace(port=os.ttyname(slave),baud=115200,enable_motion=False,allow_fire=False))
    parser=Parser();sequence=0;feedbacks=[]
    bridge.create_subscription(GimbalToVision,'/gimbal_to_vision',lambda m:feedbacks.append(m.bullet_speed),10)
    def sample(duration,send_feedback=True):
        nonlocal sequence
        modes=[];end=time.monotonic()+duration;next_feedback=0
        while time.monotonic()<end:
            if send_feedback and time.monotonic()>next_feedback:
                os.write(master,encode(FEEDBACK,sequence,FB.pack(1,1.,0.,0.,0.,.1,0.,.2,0.,12.,0)))
                sequence=(sequence+1)&0xffff;next_feedback=time.monotonic()+.01
            rclpy.spin_once(bridge,timeout_sec=.003)
            try:data=os.read(master,4096)
            except BlockingIOError:data=b''
            modes.extend(CMD.unpack(payload)[0] for kind,seq,payload in parser.feed(data) if kind==COMMAND)
        return modes
    m=VisionToGimbal();m.mode=2;m.yaw=.1;m.pitch=.2
    bridge.command(m)
    default=sample(.08);assert default and set(default)=={0},default
    assert feedbacks and feedbacks[-1]==12.,feedbacks
    bridge.gate.enable_motion=True;bridge.command(m)
    aim=sample(.08);assert aim and 1 in aim and 2 not in aim,aim
    bridge.gate.allow_fire=True;bridge.command(m)
    fire=sample(.08);assert fire.count(2)==1,fire
    bridge.command(m)
    lost=sample(.25,False);assert lost[-1]==0,lost
    bridge.close();bridge.destroy_node();os.close(master);os.close(slave)
    camera=Camera(Namespace(source=a.video,calibration=a.calibration,fps=20.,exposure=None))
    observer=rclpy.create_node('camera_replay_observer');images=[];infos=[]
    observer.create_subscription(Image,'/camera/image_raw',lambda m:images.append((m.width,m.height,m.header.stamp.sec,m.header.stamp.nanosec)),qos_profile_sensor_data)
    observer.create_subscription(CameraInfo,'/camera/camera_info',lambda m:infos.append((m.width,m.height,m.header.stamp.sec,m.header.stamp.nanosec)),qos_profile_sensor_data)
    end=time.monotonic()+2
    while time.monotonic()<end:
        rclpy.spin_once(camera,timeout_sec=.01);rclpy.spin_once(observer,timeout_sec=.01)
        if len(images)>=8 and len(infos)>=8:break
    assert len(images)>=8 and len(infos)>=8,(len(images),len(infos))
    assert images[-1] in infos,(images[-1],infos[-1])
    camera.capture.release();camera.destroy_node();observer.destroy_node();rclpy.shutdown()
    print(json.dumps(dict(passed=True,serial_default_idle=True,fire_single_pulse=True,feedback_timeout_idle=True,camera_replay_frames=len(images),real_hardware_tested=False)),flush=True)


if __name__=='__main__':main()
