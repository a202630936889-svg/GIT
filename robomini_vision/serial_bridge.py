"""Opt-in real serial adapter; proposed protocol.py must match MCU firmware."""
import argparse
import time
import serial
import rclpy
from rclpy.node import Node
from robomini_interfaces.msg import GimbalToVision, VisionToGimbal
from .protocol import Parser, CommandGate, FEEDBACK, COMMAND, FB, encode, valid_feedback


class SerialBridge(Node):
    def __init__(self, args):
        super().__init__('real_gimbal_serial_bridge')
        self.port=serial.Serial(args.port, args.baud, timeout=0, write_timeout=.02, exclusive=True)
        self.parser=Parser()
        self.gate=CommandGate(args.enable_motion,args.allow_fire)
        self.sequence=0
        self.last_sequence=None
        self.pub=self.create_publisher(GimbalToVision,'/gimbal_to_vision',10)
        self.create_subscription(VisionToGimbal,'/vision_to_gimbal',self.command,10)
        self.create_timer(.01,self.tick)
        self.get_logger().info(f'Serial connected; motion={args.enable_motion}, fire={args.allow_fire}')

    def command(self,m):
        self.gate.update((m.mode,m.yaw,m.yaw_vel,m.yaw_acc,m.pitch,m.pitch_vel,m.pitch_acc))

    def tick(self):
        for kind,seq,payload in self.parser.feed(self.port.read(min(self.port.in_waiting,4096))):
            if kind!=FEEDBACK:
                continue
            values=FB.unpack(payload)
            if not valid_feedback(values):
                continue
            if self.last_sequence is not None:
                delta=(seq-self.last_sequence)&0xffff
                if delta==0 or delta>32767:
                    # Reaccept a rebooted MCU only after a feedback timeout.
                    if time.monotonic()-self.gate.last_feedback<.5:
                        continue
            self.last_sequence=seq
            self.gate.last_feedback=time.monotonic() if values[0]==1 else -float('inf')
            m=GimbalToVision()
            m.mode=values[0];m.q=list(values[1:5])
            m.yaw,m.yaw_vel,m.pitch,m.pitch_vel,m.bullet_speed=values[5:10]
            m.bullet_count=values[10]
            self.pub.publish(m)
        payload=self.gate.payload()
        self.port.write(encode(COMMAND,self.sequence,payload))
        self.sequence=(self.sequence+1)&0xffff

    def close(self):
        try:
            self.gate.enable_motion=False
            self.port.write(encode(COMMAND,self.sequence,self.gate.payload()))
            self.port.flush()
        finally:
            self.port.close()


def main():
    p=argparse.ArgumentParser()
    p.add_argument('--port',required=True)
    p.add_argument('--baud',type=int,default=115200)
    p.add_argument('--enable-motion',action='store_true')
    p.add_argument('--allow-fire',action='store_true')
    args=p.parse_args()
    if args.allow_fire and not args.enable_motion:
        p.error('--allow-fire also requires --enable-motion')
    rclpy.init(args=[])
    node=SerialBridge(args)
    try:rclpy.spin(node)
    except KeyboardInterrupt:pass
    finally:
        node.close();node.destroy_node()
        if rclpy.ok():rclpy.shutdown()


if __name__=='__main__':main()
