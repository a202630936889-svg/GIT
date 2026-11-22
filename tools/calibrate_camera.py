"""Calibrate from diverse chessboard photographs; dimensions are INNER corners."""
import argparse
from pathlib import Path
import json
import cv2
import numpy as np
import yaml


def calibrate(paths,columns,rows,square):
    template=np.zeros((columns*rows,3),np.float32)
    template[:,:2]=np.mgrid[:columns,:rows].T.reshape(-1,2)*square
    objects=[];images=[];accepted=[];size=None
    for path in paths:
        gray=cv2.imread(str(path),cv2.IMREAD_GRAYSCALE)
        if gray is None:continue
        current=(gray.shape[1],gray.shape[0])
        if size and current!=size:raise ValueError('Mixed image sizes')
        found,corners=cv2.findChessboardCornersSB(gray,(columns,rows),cv2.CALIB_CB_EXHAUSTIVE)
        if found:
            size=current;objects.append(template.copy());images.append(corners.astype(np.float32));accepted.append(str(path))
    if len(images)<12:raise ValueError(f'Only {len(images)} valid views; need at least 12 diverse views')
    rms,k,d,rvecs,tvecs=cv2.calibrateCamera(objects,images,size,None,None)
    errors=[]
    for obj,img,rv,tv in zip(objects,images,rvecs,tvecs):
        prediction=cv2.projectPoints(obj,rv,tv,k,d)[0]
        errors.append(float(np.sqrt(np.mean(np.sum((prediction-img)**2,axis=2)))))
    coverage=np.ptp(np.concatenate(images)[:,0,:],axis=0)/size
    if rms>1.0 or min(coverage)<.6:raise ValueError(f'Calibration quality insufficient: RMS={rms:.3f}px, coverage={coverage}; add tilted views at edges')
    return dict(image_width=size[0],image_height=size[1],camera_name='measured_camera',distortion_model='plumb_bob',
                camera_matrix=dict(rows=3,cols=3,data=k.reshape(-1).tolist()),
                distortion_coefficients=dict(rows=1,cols=int(d.size),data=d.reshape(-1).tolist()),
                rms_pixels=float(rms),per_view_rms_pixels=errors,accepted_images=accepted,
                calibration_note='Review per-view errors and independent straight-line/pose validation before use')


if __name__=='__main__':
    p=argparse.ArgumentParser();p.add_argument('directory');p.add_argument('--columns',type=int,required=True);p.add_argument('--rows',type=int,required=True)
    p.add_argument('--square-m',type=float,required=True);p.add_argument('--output',required=True)
    a=p.parse_args()
    if min(a.columns,a.rows)<3 or not .001<a.square_m<.2:p.error('Check board dimensions and square size in metres')
    paths=[x for x in Path(a.directory).iterdir() if x.suffix.lower() in ('.png','.jpg','.jpeg','.bmp')]
    data=calibrate(sorted(paths),a.columns,a.rows,a.square_m)
    Path(a.output).write_text(yaml.safe_dump(data,sort_keys=False))
    print(json.dumps({k:v for k,v in data.items() if k in ('rms_pixels','per_view_rms_pixels')},indent=2))
