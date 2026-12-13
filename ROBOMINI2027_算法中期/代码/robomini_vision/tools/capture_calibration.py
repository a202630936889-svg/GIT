"""Capture chessboard views with Space; Q quits. Does not control the gimbal."""
import argparse
from pathlib import Path
import cv2

p=argparse.ArgumentParser();p.add_argument('--source',default='0');p.add_argument('--output',required=True)
p.add_argument('--width',type=int,default=1280);p.add_argument('--height',type=int,default=720);a=p.parse_args()
folder=Path(a.output);folder.mkdir(parents=True,exist_ok=True)
source=int(a.source) if a.source.isdecimal() else a.source
camera=cv2.VideoCapture(source)
if not camera.isOpened():raise RuntimeError('Camera not found; USB must be attached to Linux first')
camera.set(cv2.CAP_PROP_FRAME_WIDTH,a.width);camera.set(cv2.CAP_PROP_FRAME_HEIGHT,a.height)
try:
    while True:
        ok,frame=camera.read()
        if not ok:raise RuntimeError('Camera disconnected')
        cv2.imshow('Calibration capture - SPACE save, Q quit',frame)
        key=cv2.waitKey(1)&255
        if key==ord('q'):break
        if key==32:
            import time
            filename=folder/f'{time.time_ns()}.png'
            if not cv2.imwrite(str(filename),frame):raise OSError('Could not save image')
            print(filename,flush=True)
finally:camera.release();cv2.destroyAllWindows()
