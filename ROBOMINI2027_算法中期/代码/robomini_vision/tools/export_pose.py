"""Export a continuous, timestamp-matched simulation clip with a pose sidebar."""
import argparse
import json
from pathlib import Path
import cv2
import numpy as np
from robomini_vision.evidence import pose_sample


def render(frame, sample):
    h, w = frame.shape[:2]
    img = np.full((h,w+480,3), (39,28,18), np.uint8)
    img[:,:w] = frame
    def line(y, msg, scale=.72, color=(247,243,235)):
        cv2.putText(img,msg,(w+24,y),cv2.FONT_HERSHEY_SIMPLEX,scale,color,2,cv2.LINE_AA)
    teal = (197,222,85)
    line(54,'03   /   CAMERA POSE',.9,teal)
    line(94,'X right    Y down    Z forward',.65)
    if sample is None:
        line(210,'No valid pose for this frame',.72,teal)
        return img
    line(155,"Image    %.3f s" % sample['image_s'])
    line(212,'X / Y / Z    (m)',.7,teal)
    line(252,'  '.join('%+.4f' % v for v in sample['xyz_m']))
    line(312,'Rotation vector    (rad)',.7,teal)
    line(352,'  '.join('%+.4f' % v for v in sample['rvec_rad']))
    line(398,'Reprojection    %.3f px' % sample['error_px'])
    if sample['command_s'] is not None:
        line(476,'Command    %.3f s' % sample['command_s'],.72,teal)
        for y,axis in [(534,'yaw'),(588,'pitch')]:
            delta = sample['delta_'+axis+'_rad']
            if delta is not None:
                line(y,'d%-5s %+.4f rad   %+.2f deg' % (axis,delta,np.degrees(delta)),.67)
    line(676,'Symmetric lamps: orientation ambiguous',.54,teal)
    return img


def main():
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument('run',type=Path)
    parser.add_argument('--mode',default='small')
    args = parser.parse_args()
    folder = args.run
    index = json.loads((folder/'frames.json').read_text())
    with (folder/'observations.jsonl').open() as log:
        rows = {r['stamp']:r for r in map(json.loads,log) if r['kind']=='vision'}
    video = cv2.VideoCapture(str(folder/'demonstration.mp4'))
    writer = None
    samples = []
    stage_finished = False
    try:
        for n, entry in enumerate(index):
            ok, frame = video.read()
            if not ok or entry['frame'] != n:
                raise ValueError('Incomplete or misaligned frame index')
            if entry["mode"] != args.mode or stage_finished:
                stage_finished = bool(samples)
                continue
            pose = pose_sample(entry,rows)
            image = render(frame,pose)
            if writer is None:
                writer = cv2.VideoWriter(str(folder/'pose.mp4'),cv2.VideoWriter_fourcc(*'mp4v'),
                                         video.get(cv2.CAP_PROP_FPS),image.shape[1::-1])
                if not writer.isOpened():
                    raise RuntimeError('No video encoder')
            writer.write(image)
            samples.append(dict(source_frame=n, stamp=entry['stamp'], pose=pose))
        if video.read()[0] or not samples:
            raise ValueError('Check video length and selected stage')
    finally:
        video.release()
        if writer is not None:
            writer.release()
    (folder/'pose.json').write_text(json.dumps(samples,indent=2))


if __name__ == '__main__':
    main()
