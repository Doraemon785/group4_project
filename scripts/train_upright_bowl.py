#!/usr/bin/env python3
"""Fit an OpenCV template from a labelled, stationary RGB-D capture burst."""
import argparse
import json
from pathlib import Path

import cv2
import numpy as np


def load_frame(path):
    with np.load(path, allow_pickle=False) as data:
        rgb = cv2.imdecode(data['rgb_png'], cv2.IMREAD_COLOR)
        if rgb is None:
            raise ValueError(f'Cannot decode {path}')
        depth = data['depth'].astype(np.float32)
        if data['encoding'].item() == '16UC1':
            depth *= .001
        return rgb, depth, data['k'], data['camera']


def fit(frames, box, rim_row):
    x, y, w, h = box
    gray_samples, colour_samples = [], []
    for filename in frames:
        rgb, *_ = load_frame(filename)
        crop = rgb[y:y+h, x:x+w]
        if crop.shape[:2] != (h, w):
            raise ValueError(f'Annotation outside image in {filename}')
        gray = cv2.cvtColor(crop, cv2.COLOR_BGR2GRAY)
        gray_samples.append(cv2.resize(gray, (24, 14), interpolation=cv2.INTER_AREA))
        body = crop[h//4:3*h//4, w//4:3*w//4]
        colour_samples.append(cv2.cvtColor(body, cv2.COLOR_BGR2HSV).reshape(-1, 3))
    template = np.rint(np.median(gray_samples, axis=0)).astype(int)
    colours = np.concatenate(colour_samples)
    low, high = np.percentile(colours, (2, 98), axis=0)
    tolerance = np.array([8, 24, 53])  # modest colour/exposure variation from one scene
    return dict(template=template.tolist(),
                hsv_low=np.maximum([0, 8, 42], np.floor(low - tolerance)).astype(int).tolist(),
                hsv_high=np.minimum([179, 255, 255], np.ceil(high + tolerance)).astype(int).tolist(),
                aspect=round(h / w, 4), rim_fraction=round((rim_row - y) / h, 4),
                frames=len(frames))


def main():
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument('capture', type=Path)
    parser.add_argument('model', type=Path)
    parser.add_argument('--box', type=int, nargs=4, required=True, metavar=('X', 'Y', 'W', 'H'))
    parser.add_argument('--rim-row', type=int, required=True)
    parser.add_argument('--frames', type=int, required=True, help='number of early frames used; leave later ones for replay')
    args = parser.parse_args()
    files = sorted(args.capture.glob('frame_*.npz'))
    x, y, w, h = args.box
    if not 1 <= args.frames <= len(files) or min(x, y) < 0 or min(w, h) < 8 or not y < args.rim_row < y+h:
        parser.error('invalid annotation or number of training frames')
    model = fit(files[:args.frames], args.box, args.rim_row)
    rows = model.pop('template')
    # Keep the tiny fitted model reviewable and avoid bundling raw site photos.
    prefix = json.dumps(model, indent=2)[:-2]
    args.model.write_text(prefix + ',\n  "template": [\n    ' + ',\n    '.join(map(str, rows)) + '\n  ]\n}\n')


if __name__ == '__main__':
    main()
