from pathlib import Path
import sys
import tempfile
import unittest
import cv2
import numpy as np
sys.path.insert(0,str(Path(__file__).resolve().parents[1]/'tools'))
from calibrate_camera import calibrate
from fit_wheel import fit


class CalibrationTests(unittest.TestCase):
    def test_wheel_circle_and_reject_poor_coverage(self):
        phases=np.linspace(0,2*np.pi,60,endpoint=False)
        points=np.column_stack([.02+.35*np.cos(phases),np.full(60,1.8),.91+.35*np.sin(phases)])
        measured=fit(points)
        np.testing.assert_allclose(measured['hub_world'],[.02,1.8,.91],atol=1e-8)
        self.assertAlmostEqual(measured['rune_radius'],.35,places=8)
        with self.assertRaises(ValueError):fit(points[:20])
        tilted=points.copy();tilted[:,1]+=.15*np.sin(phases)
        with self.assertRaises(ValueError):fit(tilted)

    def test_camera_calibration_synthetic_views(self):
        k=np.array([[600.,0,320.],[0,605.,240.],[0,0,1.]])
        pattern=np.zeros((420,600),np.uint8)
        for row in range(7):
            for col in range(10):
                pattern[row*60:(row+1)*60,col*60:(col+1)*60]=255*((row+col)%2)
        bounds=np.array([[-.15,-.105,0],[.15,-.105,0],[.15,.105,0],[-.15,.105,0]])
        src=np.array([[0.,0.],[599.,0.],[599.,419.],[0.,419.]],np.float32)
        with tempfile.TemporaryDirectory() as tmp:
            files=[]
            for i in range(18):
                rvec=np.array([-.26+.12*(i%5),-.22+.11*(i%4),-.13+.05*(i%6)])
                tvec=np.array([((i%3)-1)*.095,((i//3)%3-1)*.055,.57+.015*(i%4)])
                dst=cv2.projectPoints(bounds,rvec,tvec,k,np.zeros(5))[0][:,0,:].astype(np.float32)
                frame=cv2.warpPerspective(pattern,cv2.getPerspectiveTransform(src,dst),(640,480),borderValue=127)
                path=Path(tmp)/f'{i}.png';cv2.imwrite(str(path),frame);files.append(path)
            result=calibrate(files,9,6,.03)
            actual=np.array(result['camera_matrix']['data']).reshape(3,3)
            self.assertLess(result['rms_pixels'],.5)
            self.assertLess(abs(actual[0,0]-600)/600,.02)
            self.assertLess(abs(actual[1,1]-605)/605,.02)
            with self.assertRaises(ValueError):calibrate(files[:2],9,6,.03)


if __name__=='__main__':unittest.main()
