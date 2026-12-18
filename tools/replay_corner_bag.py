#!/usr/bin/env python3
"""Render a FLIR sqlite3 recording or a rectified video with the corner profile."""

import argparse
import csv
from pathlib import Path
import sqlite3
import struct
import sys

import cv2
import numpy as np

sys.path.insert(0, str(Path(__file__).resolve().parents[1] / 'src/camera_perception'))
from camera_perception.corner_target import CornerTargetTransition, STEERING_PATH_MODES
from camera_perception.corner_lane import CornerWidthTracker, SIZE, detect_corner, detect_wide_corner, warp_corner, warp_wide_corner


class Cdr:
    def __init__(self, data):
        if data[:2] != b'\x00\x01':
            raise ValueError('Expected little-endian CDR')
        self.data = memoryview(data)[4:]
        self.offset = 0

    def read(self, code, alignment, count=1):
        self.offset = (self.offset + alignment - 1) // alignment * alignment
        fmt = f'<{count}{code}'
        values = struct.unpack_from(fmt, self.data, self.offset)
        self.offset += struct.calcsize(fmt)
        return values

    def take(self, size):
        end = self.offset + size
        if end > len(self.data):
            raise ValueError('Incomplete CDR message')
        data = self.data[self.offset:end]
        self.offset = end
        return data

    def string(self):
        return bytes(self.take(self.read('I', 4)[0])[:-1]).decode()

    def header(self):
        self.read('I', 4, 2)
        self.string()


def camera_maps(blob):
    msg = Cdr(blob)
    msg.header()
    height, width = msg.read('I', 4, 2)
    if msg.string() != 'plumb_bob':
        raise ValueError('Expected plumb_bob camera calibration')
    distortion = msg.read('d', 8, msg.read('I', 4)[0])
    k = np.array(msg.read('d', 8, 9)).reshape(3, 3)
    r = np.array(msg.read('d', 8, 9)).reshape(3, 3)
    p = np.array(msg.read('d', 8, 12)).reshape(3, 4)
    maps = cv2.initUndistortRectifyMap(
        k, np.array(distortion), r, p[:, :3], (width, height), cv2.CV_16SC2
    )
    return (height, width), maps


def decode_image(blob, shape):
    msg = Cdr(blob)
    msg.header()
    height, width = msg.read('I', 4, 2)
    encoding = msg.string()
    msg.read('B', 1)
    step, size = msg.read('I', 4, 2)
    if encoding != 'bayer_rggb8' or (height, width) != shape:
        raise ValueError(f'Unexpected FLIR image {width}×{height} {encoding}')
    raw = np.frombuffer(msg.take(size), np.uint8).reshape(height, step)[:, :width]
    return cv2.cvtColor(raw, cv2.COLOR_BayerRGGB2BGR)


def bag_frames(path):
    with sqlite3.connect(path.resolve().as_uri() + '?mode=ro', uri=True) as db:
        topics = dict(db.execute('SELECT name, id FROM topics'))
        images = topics['/flir_camera/image_raw']
        info = topics['/flir_camera/camera_info']
        blob, = db.execute('SELECT data FROM messages WHERE topic_id=? LIMIT 1', (info,)).fetchone()
        shape, maps = camera_maps(blob)
        first, last, count = db.execute(
            'SELECT min(timestamp), max(timestamp), count(*) FROM messages WHERE topic_id=?',
            (images,),
        ).fetchone()
        if count < 2 or last <= first:
            raise ValueError('Expected a recording with at least two timestamped images')
        yield (count - 1) * 1e9 / (last - first)
        frames = db.execute(
            'SELECT timestamp, data FROM messages WHERE topic_id=? ORDER BY timestamp', (images,)
        )
        for stamp, data in frames:
            original = decode_image(data, shape)
            rectified = cv2.remap(original, *maps, cv2.INTER_LINEAR)
            yield (stamp - first) / 1e9, original, rectified


def video_frames(path):
    video = cv2.VideoCapture(str(path))
    try:
        fps = video.get(cv2.CAP_PROP_FPS)
        if not video.isOpened() or fps <= 0:
            raise ValueError(f'Could not read video {path}')
        yield fps
        index = 0
        while True:
            ok, frame = video.read()
            if not ok:
                break
            if frame.shape[:2] != SIZE[::-1]:
                raise ValueError(f'Rectified replay input must be {SIZE[0]}×{SIZE[1]}')
            yield index / fps, frame, frame
            index += 1
    finally:
        video.release()


def main():
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument('input', type=Path, help='Unpacked rosbag .db3 or rectified video')
    parser.add_argument('output', type=Path, help='Output MP4 path')
    parser.add_argument('--rectified-video', action='store_true',
                        help='Use 960×600 video directly, without a lens remap')
    parser.add_argument("--wide", action="store_true", help="Show more of the corner sides")
    args = parser.parse_args()
    frames = video_frames(args.input) if args.rectified_video else bag_frames(args.input)
    fps = next(frames)
    args.output.parent.mkdir(parents=True, exist_ok=True)
    panel = (720, 300) if args.wide else (480, 300)
    writer = cv2.VideoWriter(str(args.output), cv2.VideoWriter_fourcc(*'mp4v'),
                             fps, (3 * panel[0], panel[1]))
    if not writer.isOpened():
        frames.close()
        raise RuntimeError('Could not open MP4 writer')

    count = 0
    tracker = CornerWidthTracker()
    transition = CornerTargetTransition()
    try:
        with args.output.with_suffix('.csv').open('w', newline='') as file:
            metrics = csv.writer(file)
            metrics.writerow(['frame', 'seconds', 'status', 'waypoints', 'tape_pixels', 'target_x', 'target_y',
                              'filtered_target_x', 'directional_pair', 'outer_pair', 'drive_waypoints'])
            for index, (seconds, original, rectified) in enumerate(frames):
                rectified = cv2.resize(rectified, SIZE, interpolation=cv2.INTER_AREA)
                if args.wide:
                    bev = warp_wide_corner(rectified)
                    overlay, centers, status, tape = detect_wide_corner(bev, tracker, seconds)
                    original = cv2.copyMakeBorder(cv2.resize(original, (480, 300)),
                                                  0, 0, 120, 120, cv2.BORDER_CONSTANT)
                else:
                    bev = warp_corner(rectified)
                    overlay, centers, status, tape = detect_corner(bev, tracker, seconds)
                tiles = [cv2.resize(frame, panel, interpolation=cv2.INTER_AREA)
                         for frame in (original, bev, overlay)]
                for tile, title in zip(tiles, (f'FLIR   {seconds:.1f}s', 'BEV', 'LANE')):
                    cv2.rectangle(tile, (0, 269), (panel[0] - 1, 299), (20, 20, 20), -1)
                    cv2.putText(tile, title, (10, 291), cv2.FONT_HERSHEY_SIMPLEX,
                                0.55, (245, 245, 245), 1, cv2.LINE_AA)
                writer.write(np.hstack(tiles))
                usable = bool(centers) and status in STEERING_PATH_MODES
                target = min(centers, key=lambda point: abs(point[1] - 350)) if usable else ('', '')
                if usable:
                    filtered_x = f'{transition.update(target[0], status, seconds):.3f}'
                else:
                    transition.reset()
                    filtered_x = ''
                metrics.writerow([index, f'{seconds:.6f}', status, len(centers), tape,
                                  *target, filtered_x, int(tracker.directional), int(tracker.outer_pair),
                                  len(centers) if usable else 0])
                count += 1
    finally:
        writer.release()
        frames.close()
    if count == 0:
        raise RuntimeError('No input frames were decoded')
    print(f'Rendered {count} frames at {fps:.2f} fps to {args.output}')


if __name__ == '__main__':
    main()
