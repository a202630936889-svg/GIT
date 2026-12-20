"""Replay unannotated audit02 simulator images and compare with a frozen baseline."""
import json
from pathlib import Path
import cv2
import numpy as np
from robomini_vision.core import LampDetector

ROOT = Path(__file__).resolve().parents[1] / 'tests/fixtures/audit02'


def variants(image):
    yield 'original', image
    yield 'brightness_65pct', cv2.convertScaleAbs(image, alpha=.65)
    yield 'gaussian_sigma_1', cv2.GaussianBlur(image, (5, 5), 1.)
    noise = np.random.default_rng(2027).normal(0, 6, image.shape)
    yield 'noise_sigma_6', np.clip(image + noise, 0, 255).astype(np.uint8)


def measure(detector, image):
    items = detector.detect(image)[0]
    return sorted([[i.state, *[round(float(x), 3) for x in i.center]] for i in items])


def match(expected, observed, tolerance=2.):
    remaining = list(observed)
    for state, x, y in expected:
        for i, (other, u, v) in enumerate(remaining):
            if state == other and (x-u)**2 + (y-v)**2 <= tolerance**2:
                remaining.pop(i)
                break
        else:
            return False
    return not remaining


def replay():
    baseline = json.loads((ROOT/'baseline.json').read_text())
    if not baseline or set(baseline) != {p.name for p in ROOT.glob('*.png')}:
        raise ValueError('Fixture inventory differs from baseline')
    detector = LampDetector('blue')
    for name, expected in baseline.items():
        image = cv2.imread(str(ROOT/name))
        if image is None:
            raise ValueError('Unreadable fixture: ' + name)
        for variant, frame in variants(image):
            observed = measure(detector, frame)
            yield dict(name=name, variant=variant, matched=match(expected, observed),
                       expected=expected, observed=observed)


if __name__ == '__main__':
    results = list(replay())
    print(json.dumps(results, indent=2))
    raise SystemExit(int(any(not r['matched'] and r['variant']=='original' for r in results)))
