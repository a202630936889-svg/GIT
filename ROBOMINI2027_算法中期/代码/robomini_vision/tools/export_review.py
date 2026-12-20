"""Add Chinese review strips outside original simulator frames. Requires ffmpeg."""
import argparse
from collections import Counter
from functools import lru_cache
import json
from pathlib import Path
import subprocess
import cv2
import numpy as np
from PIL import Image, ImageDraw, ImageFont

MODES = {'fixed':'固定靶', 'random_fixed':'随机固定靶', 'small':'小能量机关', 'big':'大能量机关'}


def export(folder, out, font):
    frames = json.loads((folder/'frames.json').read_text())
    result = json.loads((folder/'result.json').read_text())
    with (folder/'observations.jsonl').open() as f:
        rows = {r['stamp']:r for r in map(json.loads,f) if r['kind']=='vision'}
    if not result['passed'] or frames[-1]['counts'] != result['score']['mode_hits']:
        raise ValueError('Final overlay and results must match')
    cap = cv2.VideoCapture(str(folder/'demonstration.mp4'))
    fps = cap.get(cv2.CAP_PROP_FPS)
    width = int(cap.get(cv2.CAP_PROP_FRAME_WIDTH))
    height = int(cap.get(cv2.CAP_PROP_FRAME_HEIGHT))
    face = ImageFont.truetype(font, 27, index=2)
    small = ImageFont.truetype(font, 22, index=2)

    @lru_cache(maxsize=64)
    def strip(title, detail):
        canvas = Image.new('RGB',(width,76),'#10283c')
        draw = ImageDraw.Draw(canvas)
        draw.rectangle((0,0,8,76),fill='#44dec1')
        draw.text((32,36),title,font=face,fill='white',anchor='lm')
        draw.text((width-30,36),detail,font=small,fill='#83edd4',anchor='rm')
        return cv2.cvtColor(np.asarray(canvas),cv2.COLOR_RGB2BGR)

    def encoder(name):
        return subprocess.Popen(['ffmpeg','-loglevel','error','-nostdin','-y','-f','rawvideo',
            '-pix_fmt','bgr24','-s',f'{width}x{height+76}','-r',str(fps),'-i','-',
            '-c:v','libx264','-crf','16','-preset','veryfast','-pix_fmt','yuv420p',
            '-movflags','+faststart',str(out/name)],stdin=subprocess.PIPE)

    out.mkdir(exist_ok=True, parents=True)
    full = encoder('04_四阶段仿真演示.mp4')
    lamp = encoder('01_灯效识别与标注.mp4')
    selected = []
    try:
        for i, entry in enumerate(frames):
            ok, frame = cap.read()
            if not ok or entry['frame'] != i:
                raise ValueError('Missing or misaligned video frame')
            mode = entry['mode']
            counts = entry['counts']
            if counts == result['score']['mode_hits']:
                bar = strip('04    四阶段完成    /    仿真验收',
                            '最终有效命中  %d    ·    仿真积分  %d' % (sum(counts),result['score']['total']))
            else:
                bar = strip('04    四阶段仿真    /    '+MODES[mode], '各阶段有效命中     '+'    /    '.join(map(str,counts)))
            full.stdin.write(bar.tobytes())
            full.stdin.write(frame.tobytes())
            if mode=='random_fixed' and (not selected or selected[-1]+1 == i):
                selected.append(i)
                states = Counter(d['state'] for d in rows[entry['stamp']]['detections'])
                bar = strip('01    灯效识别    /    随机固定靶',
                            '当前检测    待激活（四条） %d       已激活（两条） %d' %
                            (states['pending'], states['active']))
                lamp.stdin.write(bar.tobytes())
                lamp.stdin.write(frame.tobytes())
        if cap.read()[0] or not selected:
            raise ValueError('Unexpected video duration or missing stage')
    finally:
        cap.release()
        for proc in (full,lamp):
            proc.stdin.close()
        codes = [proc.wait() for proc in (full,lamp)]
        if any(codes):
            raise RuntimeError('Video export failed')
    print('Lamp clip source frames:', selected[0], selected[-1])


if __name__ == '__main__':
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument('run', type=Path)
    parser.add_argument('output', type=Path)
    parser.add_argument('--font',default='/usr/share/fonts/opentype/noto/NotoSansCJK-Regular.ttc')
    args = parser.parse_args()
    export(args.run,args.output,args.font)
