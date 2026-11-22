"""Image-only lamp detection, calibrated geometry, tracking and interception.

This module has no ROS dependency and never reads simulator target state.
Units: metres, radians, seconds. Camera coordinates: right, down, forward.
"""
from dataclasses import dataclass
from collections import deque
import math
import cv2
import numpy as np


@dataclass
class Detection:
    state: str
    center: np.ndarray
    points: np.ndarray
    confidence: float
    bars: list


class LampDetector:
    def __init__(self, side='blue', minimum_area=8):
        self.side = side
        self.minimum_area = minimum_area

    def detect(self, image):
        hsv = cv2.cvtColor(image, cv2.COLOR_BGR2HSV)
        if self.side == 'blue':
            mask = cv2.inRange(hsv, (80, 95, 80), (138, 255, 255))
        else:
            mask = cv2.inRange(hsv, (0, 95, 80), (20, 255, 255))
            mask |= cv2.inRange(hsv, (160, 95, 80), (179, 255, 255))
        contours, _ = cv2.findContours(mask, cv2.RETR_EXTERNAL, cv2.CHAIN_APPROX_SIMPLE)
        bars = []
        for contour in contours:
            area = cv2.contourArea(contour)
            if not self.minimum_area <= area <= 9000:
                continue
            rectangle = cv2.minAreaRect(contour)
            short, long = sorted(rectangle[1])
            if short < 2 or not 1.3 < long / short < 4.5:
                continue
            if area / (short * long) < .60:
                continue
            moments = cv2.moments(contour)
            center = np.array([moments['m10'], moments['m01']]) / moments['m00']
            box = cv2.boxPoints(rectangle)
            edges = np.roll(box, -1, axis=0) - box
            axis = max(edges, key=np.linalg.norm)
            axis /= np.linalg.norm(axis)
            bars.append(dict(center=center, length=long, axis=axis, box=box))
        unseen = set(range(len(bars)))
        groups = []
        while unseen:
            component = {unseen.pop()}
            frontier = list(component)
            while frontier:
                i = frontier.pop()
                connected = {j for j in unseen if np.linalg.norm(bars[i]['center'] - bars[j]['center']) < 3.1 * max(bars[i]['length'], bars[j]['length'])}
                unseen -= connected
                component |= connected
                frontier.extend(connected)
            groups.append([bars[i] for i in component])
        detections = []
        for group in groups:
            if len(group) not in (2, 4):
                continue
            points = np.array([b['center'] for b in group])
            center = points.mean(axis=0)
            vectors = points - center
            radii = np.linalg.norm(vectors, axis=1)
            if min(radii) < 3 or max(radii) / min(radii) > 1.7:
                continue
            alignment = np.mean([abs(np.dot(v / np.linalg.norm(v), b['axis'])) for v, b in zip(vectors, group)])
            if alignment < .83:
                continue
            ratio = np.median(radii) / np.median([b['length'] for b in group])
            if not .7 < ratio < 1.7:
                continue
            angles = np.arctan2(vectors[:, 1], vectors[:, 0])
            points = points[np.argsort(angles)]
            if len(group) == 4:
                opposite = np.linalg.norm((points[0] + points[2]) / 2 - (points[1] + points[3]) / 2)
                if opposite > .25 * np.mean(radii):
                    continue
            confidence = float(np.clip(alignment * (1 - .25 * np.std(radii) / np.mean(radii)), 0, 1))
            detections.append(Detection('pending' if len(group) == 4 else 'active', center, points, confidence, group))
        return detections, mask


def rotation(yaw, pitch, base_yaw=0):
    y = yaw + base_yaw
    cy, sy, cp, sp = math.cos(y), math.sin(y), math.cos(pitch), math.sin(pitch)
    return np.array([[cy, -sy*cp, sy*sp], [sy, cy*cp, -cy*sp], [0, sp, cp]])


OPTICAL_TO_BODY = np.array([[1., 0, 0], [0, 0, 1], [0, -1, 0]])


def imu_angles(q, base_yaw=0., world_yaw_offset=0.):
    q=np.asarray(q,dtype=float)
    if q.shape!=(4,) or not np.all(np.isfinite(q)) or np.linalg.norm(q)<.5:
        return None
    w,x,y,z=q/np.linalg.norm(q)
    yaw=math.atan2(2*(x*y+w*z),1-2*(y*y+z*z))+world_yaw_offset-base_yaw
    pitch=math.atan2(2*(y*z+w*x),1-2*(x*x+y*y))
    return math.atan2(math.sin(yaw),math.cos(yaw)),pitch


class Geometry:
    def __init__(self, config):
        self.pivot = np.array(config['pivot_world'], dtype=float)
        self.hub = np.array(config['hub_world'], dtype=float)
        self.radius = float(config.get('rune_radius', .35))
        self.camera_offset = np.array(config['camera_offset_body'], dtype=float)
        self.optical_to_body = np.array(config.get('optical_to_body', OPTICAL_TO_BODY), dtype=float)
        if self.optical_to_body.shape != (3,3) or not np.allclose(self.optical_to_body.T@self.optical_to_body,np.eye(3),atol=1e-4) or np.linalg.det(self.optical_to_body)<.999:
            raise ValueError('optical_to_body must be a proper 3x3 rotation')
        self.muzzle_offset = np.array(config['muzzle_offset_body'], dtype=float)
        self.base_yaw = float(config.get('base_yaw', 0))
        self.lamp_radius = float(config.get('lamp_radius', .0475))
        self.gravity = float(config.get('gravity', 9.81))
        self.pitch_limits = config.get('pitch_limits', [-.174533, .785398])

    def camera_pose(self, yaw, pitch):
        body = rotation(yaw, pitch, self.base_yaw)
        return self.pivot + body @ self.camera_offset, body @ self.optical_to_body

    def pnp(self, detection, matrix, distortion):
        if detection.state != 'pending':
            return None
        angles = np.arange(4) * math.pi / 2 - math.pi
        objects = np.column_stack((self.lamp_radius * np.cos(angles), self.lamp_radius * np.sin(angles), np.zeros(4)))
        success, rvecs, tvecs, errors = cv2.solvePnPGeneric(objects, detection.points.astype(float), matrix, distortion, flags=cv2.SOLVEPNP_IPPE)
        if not success:
            return None
        options = [(float(error[0]), r, t[:, 0]) for r, t, error in zip(rvecs, tvecs, errors) if t[2, 0] > 0]
        if not options:
            return None
        error, rvec, translation = min(options, key=lambda option: option[0])
        if error > 2 or not .3 < translation[2] < 12:
            return None
        return translation, rvec[:, 0], error

    def position(self, detection, matrix, distortion, yaw, pitch):
        camera, orientation = self.camera_pose(yaw, pitch)
        normalized = cv2.undistortPoints(detection.center.reshape(1, 1, 2), matrix, distortion)[0, 0]
        ray = orientation @ np.array([*normalized, 1.])
        if abs(ray[1]) < .05:
            return None
        distance = (self.hub[1] - camera[1]) / ray[1]
        if distance <= 0:
            return None
        position = camera + distance * ray
        radial = position[[0, 2]] - self.hub[[0, 2]]
        if not .6 * self.radius < np.linalg.norm(radial) < 1.4 * self.radius:
            return None
        theta = math.atan2(radial[1], radial[0])
        return position, theta

    def point(self, theta):
        return self.hub + self.radius * np.array([math.cos(theta), 0, math.sin(theta)])

    def ballistic(self, target, speed, initial=(0., .2)):
        if not math.isfinite(speed) or speed <= 1:
            return None
        yaw, pitch = initial
        for _ in range(5):
            muzzle = self.pivot + rotation(yaw, pitch, self.base_yaw) @ self.muzzle_offset
            dx, dy, dz = target - muzzle
            d = math.hypot(dx, dy)
            forward = np.array([-math.sin(self.base_yaw), math.cos(self.base_yaw)])
            yaw = math.atan2(forward[0]*dy-forward[1]*dx, forward[0]*dx+forward[1]*dy)
            discriminant = speed**4 - self.gravity * (self.gravity*d*d + 2*dz*speed*speed)
            if discriminant < 0 or d < .05:
                return None
            pitch = math.atan((speed*speed - math.sqrt(discriminant)) / (self.gravity*d))
        if not -math.pi/2 <= yaw <= math.pi/2 or not self.pitch_limits[0] <= pitch <= self.pitch_limits[1]:
            return None
        return yaw, pitch, d / (speed * math.cos(pitch))


class PhaseTracker:
    """Unwrap fivefold-symmetric observations, then fit a short local polynomial."""
    PERIOD = 2 * math.pi / 5

    def __init__(self, window=.30):
        self.samples = deque()
        self.window = window
        self.t = None
        self.phase = self.velocity = self.acceleration = 0.
        self.residual = math.inf

    def add(self, t, theta):
        if self.t is None or t <= self.t or t - self.t > .35:
            self.samples.clear()
            phase = theta
        else:
            predicted = self.predict(t)
            phase = theta + round((predicted-theta) / self.PERIOD) * self.PERIOD
        self.samples.append((t, phase))
        while self.samples and t - self.samples[0][0] > self.window:
            self.samples.popleft()
        self.t = t
        self.phase = phase
        if len(self.samples) >= 5 and t - self.samples[0][0] > .075:
            data = np.array(self.samples)
            times = data[:, 0] - t
            weights = np.linspace(.5, 1, len(times))
            linear = np.polyfit(times, data[:, 1], 1, w=weights)
            quadratic = np.polyfit(times, data[:, 1], 2, w=weights)
            linear_error = np.sqrt(np.mean((np.polyval(linear, times)-data[:, 1])**2))
            quadratic_error = np.sqrt(np.mean((np.polyval(quadratic, times)-data[:, 1])**2))
            use_quadratic = -times[0] > .22 and abs(2*quadratic[0]) < 3.5 and quadratic_error < .75*linear_error
            coefficients = quadratic if use_quadratic else np.array([0., *linear])
            self.acceleration = float(coefficients[0]*2)
            self.velocity = float(np.clip(coefficients[1], -4.5, 4.5))
            self.phase = float(coefficients[2])
            if abs(self.velocity) < .12 and np.std(data[:, 1]) < .015:
                self.velocity = self.acceleration = 0.
            self.residual = float(np.sqrt(np.mean((np.polyval(coefficients, times)-data[:, 1])**2)))
        else:
            self.velocity = self.acceleration = 0.
            self.residual = math.inf

    def predict(self, t):
        dt = t - self.t if self.t is not None else 0
        return self.phase + self.velocity*dt + .5*self.acceleration*dt*dt

    @property
    def ready(self):
        return len(self.samples) >= 5 and self.residual < .035


def intercept(geometry, tracker, theta, observed_t, now, speed, latency=.025):
    flight = .17
    result = None
    for _ in range(4):
        horizon = now + latency + flight
        future_theta = theta + tracker.predict(horizon) - tracker.predict(observed_t)
        point = geometry.point(future_theta)
        result = geometry.ballistic(point, speed)
        if result is None:
            return None
        flight = result[2]
    return result, point, future_theta
