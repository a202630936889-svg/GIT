"""Estimate wheel centre/radius from measured world X,Y,Z points (CSV header)."""
import argparse
import json
import numpy as np


def fit(points):
    points=np.asarray(points,dtype=float)
    if len(points)<20 or not np.all(np.isfinite(points)):raise ValueError('Need >=20 finite points spanning the wheel')
    center=points.mean(axis=0)
    _,singular,v=np.linalg.svd(points-center,full_matrices=False)
    normal=v[-1]
    tilt=np.arccos(np.clip(abs(normal[1]),0,1))
    if tilt>.05:raise ValueError('Wheel plane is tilted >0.05rad relative to world Y; align world axes before using controller')
    x,z=points[:,0],points[:,2]
    design=np.column_stack([2*x,2*z,np.ones(len(x))])
    cx,cz,c=np.linalg.lstsq(design,x*x+z*z,rcond=None)[0]
    radius=float(np.sqrt(c+cx*cx+cz*cz))
    errors=np.sqrt((x-cx)**2+(z-cz)**2)-radius
    phases=np.arctan2(z-cz,x-cx)
    gaps=np.diff(np.r_[np.sort(phases),np.sort(phases)[0]+2*np.pi])
    if max(gaps)>np.pi or np.sqrt(np.mean(errors**2))>.015:raise ValueError('Insufficient angular coverage or >15mm circle-fit RMS')
    return dict(hub_world=[float(cx),float(np.median(points[:,1])),float(cz)],rune_radius=radius,
                circle_rms_m=float(np.sqrt(np.mean(errors**2))),plane_rms_m=float(np.sqrt(np.mean(((points-center)@normal)**2))),
                plane_tilt_rad=float(tilt),samples=len(points),note='Coordinates must refer to impact plane; LED-front points require measured surface offset correction')


if __name__=='__main__':
    p=argparse.ArgumentParser();p.add_argument('csv');p.add_argument('--output',required=True);a=p.parse_args()
    data=np.genfromtxt(a.csv,delimiter=',',names=True)
    result=fit(np.column_stack([data['x'],data['y'],data['z']]))
    from pathlib import Path
    Path(a.output).write_text(json.dumps(result,indent=2));print(json.dumps(result,indent=2))
