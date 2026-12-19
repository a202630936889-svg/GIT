"""Offline diagnostics. These statistics never affect the controller."""
from collections import Counter
import math
import numpy as np


def complete(counts):
    return len(counts) == 4 and all(n >= 5 for n in counts)


def describe(values):
    v = [x for x in values if math.isfinite(x)]
    if not v:
        return None
    return dict(count=len(v), median=float(np.median(v)),
                p95=float(np.percentile(v, 95)), maximum=float(max(v)))


def summarize(metrics, hits, times):
    classes = Counter()
    poses = {}
    offsets = []
    valid = [h['stamp'] for h in hits if h['valid']]
    for m in metrics:
        if m['kind'] == 'pose':
            poses.setdefault(m['mode'], []).append(m['pnp_error_m'])
        elif m['kind'] == 'classification':
            classes[(m['expected'], m['predicted'])] += 1
            if m['predicted'] == 'missed' and m.get('stamp') is not None and valid:
                t = m['stamp']
                offsets.append(min(valid, key=lambda x: abs(x-t)) - t)
    return dict(confusion=[dict(expected=a, predicted=b, count=n)
                           for (a,b),n in sorted(classes.items())],
                pnp_error_m_by_stage={k: describe(v) for k,v in poses.items()},
                processing_ms=describe(times),
                misses_with_hit_reference=len(offsets),
                misses_within_150ms_before_hit=sum(0 <= x <= .150000001 for x in offsets))


def pose_sample(frame, statuses):
    """Never forward-fill missing detections or borrow adjacent image poses."""
    row = statuses.get(frame['stamp'])
    if not row or not row['target']:
        return None
    target, command = row['target'], row['command']
    return dict(image_s=frame['stamp'], command_s=command.get('stamp'),
                xyz_m=target['pnp_camera'], rvec_rad=target['pnp_rvec'],
                error_px=target['reprojection_error'],
                delta_yaw_rad=command.get('delta_yaw'),
                delta_pitch_rad=command.get('delta_pitch'))
