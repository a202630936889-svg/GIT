import math
from pathlib import Path
import unittest
import cv2
import numpy as np
import yaml
from robomini_vision.core import LampDetector,Detection,Geometry,PhaseTracker,rotation,intercept,imu_angles

ROOT=Path(__file__).resolve().parents[1]


def synthetic(state,angle,side,scale=1.,noise=0,brightness=1.):
    image=np.full((360,480,3),30,np.uint8)
    center=np.array([240.,180.]);radius=28*scale
    for a in ([0,math.pi/2,math.pi,3*math.pi/2] if state=='pending' else [0,math.pi]):
        theta=a+angle
        point=center+radius*np.array([math.cos(theta),math.sin(theta)])
        box=cv2.boxPoints((tuple(point),(22*scale,8*scale),theta*180/math.pi))
        color=(255,85,15) if side=='blue' else (15,55,255)
        cv2.fillConvexPoly(image,np.int32(box),color)
    if noise:
        image=np.uint8(np.clip(image.astype(float)+np.random.default_rng(5).normal(0,noise,image.shape),0,255))
        image=cv2.GaussianBlur(image,(3,3),.6)
    return np.uint8(image*brightness)


class CoreTests(unittest.TestCase):
    def setUp(self):self.g=Geometry(yaml.safe_load((ROOT/'config/simulation.yaml').read_text()))

    def test_lamps_rotations_colors_and_noise(self):
        for side in ('red','blue'):
            for state in ('pending','active'):
                for angle in np.linspace(0,1.5,6):
                    for scale in (.7,1.,1.5):
                        with self.subTest(side=side,state=state,angle=angle,scale=scale):
                            detections,_=LampDetector(side).detect(synthetic(state,angle,side,scale,8,.75))
                            self.assertEqual([d.state for d in detections],[state])
                            self.assertLess(np.linalg.norm(detections[0].center-[240,180]),1.5)

    def test_reject_wrong_color_and_round_glare(self):
        self.assertFalse(LampDetector('red').detect(synthetic('pending',.3,'blue'))[0])
        img=np.zeros((360,480,3),np.uint8)
        for x in (80,160,240,320):cv2.circle(img,(x,120),10,(255,80,0),-1)
        self.assertFalse(LampDetector().detect(img)[0])

    def test_pnp_known_projection(self):
        k=np.array([[1100.,0,640],[0,1100,360],[0,0,1]])
        a=np.arange(4)*math.pi/2-math.pi
        objects=np.column_stack([.0475*np.cos(a),.0475*np.sin(a),np.zeros(4)])
        expected=np.array([.21,.06,1.95])
        points=cv2.projectPoints(objects,np.array([.15,.2,.3]),expected,k,np.zeros(5))[0][:,0,:]
        center=points.mean(axis=0);points=points[np.argsort(np.arctan2(*(points-center)[:,::-1].T))]
        detection=Detection('pending',center,points,1.,[])
        translation,_,error=self.g.pnp(detection,k,np.zeros(5))
        np.testing.assert_allclose(translation,expected,atol=1e-5)
        self.assertLess(error,1e-5)

    def test_mount_and_coordinate_roundtrip(self):
        # Independent plugin measurements; guards the 145mm pitch-pivot mistake.
        yaw,pitch=.198267,.348263
        muzzle=self.g.pivot+rotation(yaw,pitch)@np.array([0.,.095,-.145])
        np.testing.assert_allclose(muzzle,[-.027335,-1.933938,.536125],atol=5e-4)
        for yaw,pitch in ((0,.2),(.2,.4),(-.3,.05)):
            origin,r=self.g.camera_pose(yaw,pitch)
            p=np.array([.1,0.,.9]);optical=r.T@(p-origin)
            np.testing.assert_allclose(origin+r@optical,p,atol=1e-12)

    def test_imu_initial_reference_for_both_sides(self):
        from scipy.spatial.transform import Rotation
        for base,offset in ((0.,0.),(math.pi,math.pi)):
            for yaw,pitch in ((0.,.2),(-.23,.4),(.3,-.1)):
                q=Rotation.from_matrix(rotation(yaw,pitch)).as_quat()
                np.testing.assert_allclose(imu_angles([q[3],*q[:3]],base,offset),[yaw,pitch],atol=1e-12)
        self.assertIsNone(imu_angles([float('nan'),0,0,0]))

    def test_fivefold_tracking_switches_and_prediction(self):
        tracker=PhaseTracker()
        for i,t in enumerate(np.arange(0,2,.02)):
            phase=-1.0472*t
            observed=phase+(i//13)*2*math.pi/5
            observed=math.atan2(math.sin(observed),math.cos(observed))
            tracker.add(t,observed)
        self.assertTrue(tracker.ready)
        self.assertAlmostEqual(tracker.velocity,-1.0472,places=6)
        self.assertAlmostEqual(tracker.predict(t+.2)-tracker.predict(t),-.20944,places=6)
        tracker.add(t+1,.2)
        self.assertFalse(tracker.ready)

    def test_accelerating_prediction(self):
        tracker=PhaseTracker()
        for t in np.arange(0,1,.02):tracker.add(t,-.8*t-.5*.9*t*t)
        self.assertTrue(tracker.ready)
        self.assertAlmostEqual(tracker.acceleration,-.9,places=5)
        self.assertLess(abs(tracker.predict(t+.2)-(-.8*(t+.2)-.45*(t+.2)**2)),.002)

    def test_ballistic_forward_trajectory(self):
        for theta in np.linspace(-math.pi,math.pi,30):
            target=self.g.point(theta)
            yaw,pitch,flight=self.g.ballistic(target,12.)
            muzzle=self.g.pivot+rotation(yaw,pitch)@self.g.muzzle_offset
            direction=rotation(yaw,pitch)@np.array([0.,1.,0.])
            actual=muzzle+12*flight*direction+np.array([0,0,-.5*9.81*flight**2])
            np.testing.assert_allclose(actual,target,atol=2e-5)
        self.assertIsNone(self.g.ballistic(self.g.point(0),float('nan')))
        self.assertIsNone(self.g.ballistic(np.array([0,100,100]),2.))


if __name__=='__main__':unittest.main()
