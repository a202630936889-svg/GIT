"""Independent SIMULATION evaluator. Truth is read here, never by vision_node.

Run with no other vision controller. Resets virtual world, starts image-only
controller, records wall-time video, and saves raw observations for audit.
"""
import argparse
from collections import deque
import json
import math
import os
from pathlib import Path
import signal
import subprocess
import time
import cv2
import numpy as np
import rclpy
from rclpy.node import Node
from rclpy.qos import qos_profile_sensor_data
from cv_bridge import CvBridge
from sensor_msgs.msg import Image, CameraInfo
import yaml
from .core import Geometry
from .evidence import complete, summarize
from std_msgs.msg import String
from std_srvs.srv import Trigger
from robomini_interfaces.msg import RuneState, RuneHit, ScoreBoard, GimbalToVision


def stamp(value):
    return value.sec + value.nanosec*1e-9


class Assessment(Node):
    def __init__(self, output, side, config):
        super().__init__('independent_vision_assessment')
        self.output, self.side = output, side
        if (output/'observations.jsonl').exists():
            raise FileExistsError('Use a new output directory to preserve previous assessment evidence')
        output.mkdir(parents=True, exist_ok=True)
        self.raw = (output/'observations.jsonl').open('w')
        self.score = None
        self.truth = deque(maxlen=100)
        self.hits, self.metrics = [], []
        self.latest_frame = None
        self.frame_counts = []
        self.frame_index = []
        self.written_counts = []
        self.processing_times = []
        self.frames_written = 0
        self.first_final_frame = None
        self.writer = None
        self.stage_frames = set()
        self.motion = {mode: [] for mode in ('fixed', 'random_fixed', 'small', 'big')}
        self.bridge = CvBridge()
        self.geometry=Geometry(config)
        self.k=None
        self.distortion=np.zeros(5)
        self.last_raw=-100.
        self.stage_quality={}
        self.baseline_score=None
        self.feedback_count=None
        self.measured_shots=0
        self.recording=False
        self.create_subscription(RuneState, '/rune/state', self.state, 100)
        self.create_subscription(RuneHit, '/rune/hit', self.hit, 100)
        self.create_subscription(ScoreBoard, '/score', self.scored, 100)
        self.create_subscription(String, '/vision/status', self.status, 50)
        self.create_subscription(Image, '/vision/debug_image', self.image, qos_profile_sensor_data)
        self.create_subscription(Image, '/camera/image_raw', self.raw_image, qos_profile_sensor_data)
        self.create_subscription(CameraInfo, '/camera/camera_info', self.calibration, qos_profile_sensor_data)
        self.create_subscription(GimbalToVision, '/gimbal_to_vision', self.feedback, 100)

    def feedback(self,m):
        count=int(m.bullet_count)
        if self.recording and self.feedback_count is not None:
            delta=(count-self.feedback_count)&0xffff
            if delta<100:self.measured_shots+=delta
        self.feedback_count=count

    def calibration(self,m):
        self.k=np.array(m.k).reshape(3,3)
        self.distortion=np.array(m.d) if len(m.d) else np.zeros(5)
        self.width,self.height=m.width,m.height

    def raw_image(self,m):
        t=stamp(m.header.stamp)
        if t-self.last_raw<.7:return
        self.last_raw=t
        folder=self.output/'replay_frames';folder.mkdir(exist_ok=True)
        cv2.imwrite(str(folder/f'{t:.3f}.png'),self.bridge.imgmsg_to_cv2(m,'bgr8'))

    def state(self, m):
        row = dict(stamp=stamp(m.stamp), mode=m.mode, speed=m.speed, angle=m.hub_angle,
                   angles=[float(x) for x in m.target_angles], states=[int(x) for x in m.target_states])
        self.truth.append(row)
        self.motion[m.mode].append([row['stamp'], m.speed, m.hub_angle])
        self.raw.write(json.dumps(dict(kind='truth', **row))+'\n')

    def hit(self, m):
        row = dict(stamp=stamp(m.stamp), target=int(m.target), valid=bool(m.valid),
                   score=int(m.score), was_pending=bool(m.was_pending))
        self.hits.append(row)
        self.raw.write(json.dumps(dict(kind='hit', **row))+'\n')

    def scored(self, m):
        self.score = dict(total=int(m.total), mode_hits=[int(x) for x in m.mode_hits],
                          balls_fired=int(m.balls_fired), penalty=int(m.penalty))

    def status(self, message):
        row = json.loads(message.data)
        self.processing_times.append(row['processing_ms'])
        self.raw.write(json.dumps(dict(kind='vision', **row))+'\n')
        if not self.truth:
            return
        truth = min(self.truth, key=lambda t: abs(t['stamp']-row['stamp']))
        if abs(truth['stamp']-row['stamp']) > .06:
            return
        # Exclude target lamp transitions for state/pose metrics.
        neighbors = [t for t in self.truth if abs(t['stamp']-row['stamp']) < .10]
        if any(t['states'] != truth['states'] for t in neighbors):
            return
        dt = row['stamp']-truth['stamp']
        hub = np.array([0., -.116 if self.side == 'blue' else .116, .928])
        objects = [hub+.35*np.array([math.cos(a-truth['speed']*dt), 0, math.sin(a-truth['speed']*dt)]) for a in truth['angles']]
        visible=set(range(5))
        if self.k is not None:
            camera,orientation=self.geometry.camera_pose(*row['camera_pose_angles'])
            visible=set()
            for i,point in enumerate(objects):
                optical=orientation.T@(point-camera)
                uv=(self.k@optical)/optical[2]
                # Require the full lamp cross, not just its centre, in the frame.
                margin=self.k[0,0]*.065/max(optical[2],.1)
                if optical[2]>0 and margin<uv[0]<self.width-margin and margin<uv[1]<self.height-margin:
                    visible.add(i)
        matched = set()
        for detection in row['detections']:
            if 'position_world' not in detection:
                continue
            distances = [np.linalg.norm(np.array(detection['position_world'])-p) for p in objects]
            index = int(np.argmin(distances))
            if distances[index] < .12 and index not in matched:
                matched.add(index)
                expected = {0:'off', 1:'pending', 2:'active'}[truth['states'][index]]
                self.metrics.append(dict(kind='classification', stamp=row['stamp'], mode=truth['mode'],
                                         expected=expected, predicted=detection['state'], distance=distances[index]))
            else:
                self.metrics.append(dict(kind='classification', stamp=row['stamp'], mode=truth['mode'],expected='none',predicted=detection['state']))
        for index, state in enumerate(truth['states']):
            if state and index in visible and index not in matched:
                self.metrics.append(dict(kind='classification', stamp=row['stamp'], mode=truth['mode'],
                                         expected={1:'pending', 2:'active'}[state], predicted='missed'))
        if row['target'] and 1 in truth['states']:
            i = truth['states'].index(1)
            target = row['target']
            # PnP sees LED front surface, 12mm ahead of target impact plane.
            led = objects[i].copy()
            led[1] += -.012 if self.side == 'blue' else .012
            self.metrics.append(dict(kind='pose', mode=truth['mode'],
                                     pnp_error_m=float(np.linalg.norm(np.array(target['pnp_world'])-led)),
                                     plane_error_m=float(np.linalg.norm(np.array(target['position_world'])-objects[i])),
                                     velocity_error=float(row['motion_velocity']+truth['speed'])))

    def image(self, message):
        frame = self.bridge.imgmsg_to_cv2(message, 'bgr8').copy()
        mode = self.truth[-1]['mode'] if self.truth else 'waiting'
        hits = self.score['mode_hits'] if self.score else []
        cv2.rectangle(frame, (0, frame.shape[0]-40), (frame.shape[1], frame.shape[0]), (20,20,20), -1)
        cv2.putText(frame, f'INDEPENDENT EVALUATOR | {mode} | hits={hits} | sim={stamp(message.header.stamp):.3f}s',
                    (12, frame.shape[0]-13), cv2.FONT_HERSHEY_SIMPLEX, .6, (255,255,255), 1, cv2.LINE_AA)
        self.latest_frame = frame
        self.frame_counts = list(hits)
        self.image_stamp = stamp(message.header.stamp)
        self.image_mode = mode
        quality=sum(self.truth[-1]['states']) if self.truth else 0
        if quality>self.stage_quality.get(mode,-1):
            cv2.imwrite(str(self.output/f'{mode}.png'), frame)
            self.stage_frames.add(mode)
            self.stage_quality[mode]=quality

    def video_tick(self):
        if self.latest_frame is None:
            return
        if self.writer is None:
            h,w = self.latest_frame.shape[:2]
            self.writer = cv2.VideoWriter(str(self.output/'demonstration.mp4'), cv2.VideoWriter_fourcc(*'mp4v'), 20., (w,h))
            if not self.writer.isOpened():
                raise RuntimeError('Video encoder unavailable')
        self.writer.write(self.latest_frame)
        self.written_counts = self.frame_counts.copy()
        if complete(self.written_counts) and self.first_final_frame is None:
            self.first_final_frame = self.frames_written
            if not cv2.imwrite(str(self.output/'final.png'), self.latest_frame):
                raise OSError('Cannot save final score frame')
        self.frame_index.append(dict(frame=self.frames_written, stamp=self.image_stamp,
                                     mode=self.image_mode, counts=self.written_counts))
        self.frames_written += 1

    def finish(self, elapsed):
        if self.writer:
            self.writer.release()
        self.raw.close()
        (self.output/'frames.json').write_text(json.dumps(self.frame_index))
        classifications = [m for m in self.metrics if m['kind']=='classification']
        poses = [m for m in self.metrics if m['kind']=='pose']
        def stats(values):
            return dict(count=len(values), median=float(np.median(values)), p95=float(np.percentile(values,95)), maximum=float(max(values))) if values else None
        motion = {mode:dict(samples=len(values), speed_min=min([v[1] for v in values], default=0),
                                 speed_max=max([v[1] for v in values], default=0),
                                 angular_travel=sum(abs(b[2]-a[2]) for a,b in zip(values,values[1:]) if 0<b[0]-a[0]<.15 and abs(b[2]-a[2])<.5))
                  for mode,values in self.motion.items()}
        passed = bool(self.score and min(self.score['mode_hits'])>=5 and self.score['penalty']==0
                      and all(motion[m]['angular_travel']>.2 for m in ('small','big')))
        result = dict(passed=passed, side=self.side, wall_seconds=elapsed, score=self.score, baseline_score=self.baseline_score,
                      measured_shots=self.measured_shots, hit_rate=sum(h['valid'] for h in self.hits)/max(1,self.measured_shots), hits=self.hits, motion=motion,
                      classification=dict(count=len(classifications), correct=sum(m['expected']==m['predicted'] for m in classifications),
                                          missed=sum(m['predicted']=='missed' for m in classifications)),
                      pnp_error_m=stats([m['pnp_error_m'] for m in poses]),
                      plane_error_m=stats([m['plane_error_m'] for m in poses]),
                      metric_note='Truth at nearest stamp <=60ms, linear motion interpolation; exclude observed lamp transitions. Miss counts require full lamp cross in camera FOV; occlusion not modeled. False detections included. Pose is LED-front translation. Controller never subscribes to truth.')
        result['diagnostics'] = summarize(self.metrics, self.hits, self.processing_times)
        result['video'] = dict(frames=self.frames_written, fps=20,
                               final_counts=self.written_counts,
                               first_final_frame=self.first_final_frame,
                               complete=complete(self.written_counts))
        (self.output/'result.json').write_text(json.dumps(result, indent=2))
        (self.output/'metrics.json').write_text(json.dumps(self.metrics))
        return result


def main():
    parser = argparse.ArgumentParser()
    parser.add_argument('--output', required=True)
    parser.add_argument('--side', choices=['blue','red'], default='blue')
    parser.add_argument('--geometry-config')
    parser.add_argument('--timeout', type=float, default=100.)
    args = parser.parse_args()
    from .locking import controller_lock
    lock=controller_lock();lock.close()
    rclpy.init(args=[])
    from ament_index_python.packages import get_package_share_directory
    config=Path(args.geometry_config) if args.geometry_config else Path(get_package_share_directory('robomini_vision'))/'config/simulation.yaml'
    node = Assessment(Path(args.output).resolve(), args.side, yaml.safe_load(config.read_text()))
    controller = None
    try:
        # Only a simulator exposes /sim/reset. Refuse hardware operation.
        client = node.create_client(Trigger, '/sim/reset')
        if not client.wait_for_service(timeout_sec=8):
            raise RuntimeError('Simulator /sim/reset not found; evaluator is simulation only')
        future = client.call_async(Trigger.Request())
        rclpy.spin_until_future_complete(node, future, timeout_sec=8)
        if future.result() is None or not future.result().success:
            raise RuntimeError('Simulation reset failed')
        until = time.monotonic()+3
        while time.monotonic()<until:
            rclpy.spin_once(node, timeout_sec=.05)
        node.truth.clear(); node.motion={k:[] for k in node.motion}; node.hits.clear(); node.metrics.clear()
        node.baseline_score=node.score
        node.recording=True
        command = ['ros2','run','robomini_vision','vision_node','--ros-args','-p','use_sim_time:=true','-p','auto_fire:=true']
        if args.geometry_config:
            command += ['-p', 'geometry_config:='+str(Path(args.geometry_config).resolve())]
        log = (node.output/'controller.log').open('w')
        controller = subprocess.Popen(command, stdout=log, stderr=subprocess.STDOUT, start_new_session=True)
        start = last = next_frame = time.monotonic()
        deadline = start + args.timeout
        final_deadline = None
        while time.monotonic() < (final_deadline or deadline):
            rclpy.spin_once(node, timeout_sec=.01)
            now=time.monotonic()
            while next_frame<=now:
                node.video_tick(); next_frame+=.05
            if now-last>5:
                print(json.dumps(dict(elapsed=round(now-start,1),score=node.score)),flush=True); last=now
            if controller.poll() is not None:
                raise RuntimeError('Vision process exited; inspect controller.log')
            # Score and debug images arrive independently. Only count frames
            # whose own overlay was rendered after the final score arrived.
            if node.score and complete(node.score['mode_hits']):
                if final_deadline is None:
                    final_deadline = now + 3.
                if (node.first_final_frame is not None and
                        node.frames_written - node.first_final_frame >= 20):
                    break
        result=node.finish(time.monotonic()-start)
        print(json.dumps(result),flush=True)
    finally:
        if controller and controller.poll() is None:
            os.killpg(controller.pid, signal.SIGINT)
            try: controller.wait(timeout=8)
            except subprocess.TimeoutExpired:
                os.killpg(controller.pid, signal.SIGTERM); controller.wait(timeout=5)
        if node.writer:
            node.writer.release()
        if not node.raw.closed:
            node.raw.close()
        node.destroy_node()
        if rclpy.ok(): rclpy.shutdown()
    if not result['passed']:
        raise SystemExit(1)


if __name__=='__main__':
    main()
