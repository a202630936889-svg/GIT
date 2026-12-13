"""Preview a camera or replay a video and report observed frame delivery."""

import argparse
import json
from math import isfinite
from pathlib import Path
from statistics import median
import sys
import time

import cv2


WINDOW = 'ROBOMINI camera preview (Q or Esc to quit)'


def fourcc_name(value):
    if not isfinite(value):
        return None
    code = int(value)
    if code <= 0:
        return None
    chars = ''.join(chr((code >> shift) & 255) for shift in (0, 8, 16, 24))
    return chars if chars.isascii() and chars.isprintable() else None


def parse_args():
    parser = argparse.ArgumentParser(description=__doc__)
    source = parser.add_mutually_exclusive_group()
    source.add_argument('--source', default='0', help='camera index or device path')
    source.add_argument('--video', type=Path, help='video file for a paced replay')
    parser.add_argument('--width', type=int, default=1280)
    parser.add_argument('--height', type=int, default=720)
    parser.add_argument('--fps', type=float, default=60.0, help='requested camera FPS')
    parser.add_argument('--fourcc', help='optional camera format, e.g. MJPG')
    parser.add_argument('--duration', type=float, default=10.0, help='measurement seconds')
    parser.add_argument('--warmup', type=float, default=1.0, help='camera settling seconds')
    parser.add_argument('--no-display', action='store_true', help='measure without a preview window')
    parser.add_argument('--output', type=Path, help='folder for the JSON report and last frame')
    args = parser.parse_args()
    if min(args.width, args.height) <= 0 or not 1 <= args.fps <= 240:
        parser.error('width and height must be positive, and FPS must be 1..240')
    if not 0 < args.duration <= 600 or not 0 <= args.warmup <= 60:
        parser.error('duration must be 0..600 seconds (excluding zero), warmup must be 0..60')
    if args.fourcc and (len(args.fourcc) != 4 or not args.fourcc.isascii() or not args.fourcc.isprintable()):
        parser.error('fourcc must contain four printable ASCII characters')
    if args.video is not None and not args.video.is_file():
        parser.error(f'video file not found: {args.video}')
    return args


def capture_preview(args):
    replay = args.video is not None
    source = str(args.video) if replay else args.source
    device = int(source) if not replay and source.isdecimal() else source
    capture = cv2.VideoCapture(device)
    window_opened = False
    try:
        if not capture.isOpened():
            raise RuntimeError(f'Cannot open {source}. Check the source and whether another app has it open.')

        requests = {}
        if not replay:
            if args.fourcc:
                requests['fourcc'] = capture.set(cv2.CAP_PROP_FOURCC, cv2.VideoWriter_fourcc(*args.fourcc))
            requests['width'] = capture.set(cv2.CAP_PROP_FRAME_WIDTH, args.width)
            requests['height'] = capture.set(cv2.CAP_PROP_FRAME_HEIGHT, args.height)
            requests['fps'] = capture.set(cv2.CAP_PROP_FPS, args.fps)
        fps_reported = capture.get(cv2.CAP_PROP_FPS)
        if replay and not 0 < fps_reported < float('inf'):
            raise RuntimeError('Cannot pace the replay: the video does not report a usable FPS.')

        started = time.monotonic()
        warmup_until = started + (0.0 if replay else args.warmup)
        stamps = []
        sizes = set()
        last_frame = None
        stop_reason = 'duration'
        if not args.no_display:
            cv2.namedWindow(WINDOW, cv2.WINDOW_NORMAL)
            window_opened = True

        while True:
            if replay and stamps:
                time.sleep(max(0.0, stamps[0] + len(stamps) / fps_reported - time.monotonic()))
            ok, frame = capture.read()
            now = time.monotonic()
            if not ok:
                if replay and stamps:
                    stop_reason = 'video_end'
                    break
                raise RuntimeError(f'No frame returned from {source}.')

            height, width = frame.shape[:2]
            if now >= warmup_until:
                stamps.append(now)
                sizes.add((width, height))
                last_frame = frame

            if not args.no_display:
                view = frame.copy()
                elapsed = stamps[-1] - stamps[0] if len(stamps) > 1 else 0.0
                rate = f'{(len(stamps) - 1) / elapsed:.1f} FPS' if elapsed > 0 else 'Measuring...'
                label = f'{"VIDEO REPLAY" if replay else "LIVE CAMERA"}  {width}x{height}  {rate}'
                cv2.rectangle(view, (0, 0), (width, 34), (18, 18, 18), -1)
                cv2.putText(view, label, (8, 24), cv2.FONT_HERSHEY_SIMPLEX, 0.62, (255, 255, 255), 1, cv2.LINE_AA)
                cv2.imshow(WINDOW, view)
                if (cv2.waitKey(1) & 255) in (ord('q'), 27):
                    stop_reason = 'user_exit'
                    break
            if len(stamps) > 1 and stamps[-1] - stamps[0] >= args.duration:
                break

        if len(stamps) < 2:
            raise RuntimeError('Fewer than two measured frames. Keep the preview open after warm-up.')

        seconds = stamps[-1] - stamps[0]
        if seconds <= 0:
            raise RuntimeError('The measurement interval is too short to report FPS.')
        intervals = [(b - a) * 1000 for a, b in zip(stamps, stamps[1:])]
        return {
            'mode': 'paced_video_replay' if replay else 'live_camera',
            'source': source,
            'backend': capture.getBackendName(),
            'display_enabled': not args.no_display,
            'settings_requested': None if replay else dict(width=args.width, height=args.height, fps=args.fps, fourcc=args.fourcc),
            'settings_accepted_by_backend': None if replay else requests,
            'backend_reported_fps': fps_reported if 0 < fps_reported < float('inf') else None,
            'backend_reported_fourcc': fourcc_name(capture.get(cv2.CAP_PROP_FOURCC)),
            'observed_frame_sizes': [list(size) for size in sorted(sizes)],
            'measured_seconds': round(seconds, 3),
            'frames_read': len(stamps),
            'observed_read_fps': round((len(stamps) - 1) / seconds, 2),
            'median_read_interval_ms': round(median(intervals), 2),
            'longest_read_interval_ms': round(max(intervals), 2),
            'stop_reason': stop_reason,
            'timing_reference': 'Wall-clock times when read() returns. Exposure-to-host latency is not measured.',
        }, last_frame
    finally:
        capture.release()
        if window_opened:
            cv2.destroyWindow(WINDOW)


def main():
    args = parse_args()
    try:
        report, frame = capture_preview(args)
        payload = json.dumps(report, ensure_ascii=False, indent=2) + '\n'
        if args.output:
            args.output.mkdir(parents=True, exist_ok=True)
            ok, image = cv2.imencode('.png', frame)
            if not ok:
                raise OSError('Could not encode preview screenshot')
            (args.output / 'camera_preview.png').write_bytes(image.tobytes())
            (args.output / 'camera_report.json').write_text(payload, encoding='utf-8')
        print(payload, end='')
    except (RuntimeError, OSError, cv2.error) as exc:
        print(f'Camera preview failed: {exc}', file=sys.stderr)
        return 1
    return 0


if __name__ == '__main__':
    raise SystemExit(main())
