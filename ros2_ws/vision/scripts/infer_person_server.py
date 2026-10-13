#!/usr/bin/env python3
"""Persistent NCNN worker: newline JSON requests and responses over stdin/stdout.

Input: {"jpeg_base64": "..."}.  Output: detection JSON or FAILED status.
"""
import argparse
import base64
import json
import sys
import time
from pathlib import Path

import cv2
import ncnn
import numpy as np


def letterbox(image, size=320):
    h, w = image.shape[:2]
    scale = min(size / w, size / h)
    rw, rh = round(w * scale), round(h * scale)
    canvas = np.full((size, size, 3), 114, dtype=np.uint8)
    left, top = (size - rw) // 2, (size - rh) // 2
    canvas[top:top + rh, left:left + rw] = cv2.resize(image, (rw, rh))
    rgb = cv2.cvtColor(canvas, cv2.COLOR_BGR2RGB)
    chw = np.ascontiguousarray(rgb.transpose(2, 0, 1), dtype=np.float32) / 255.0
    return chw, scale, left, top


def decode_person(result, shape, scale, left, top, threshold):
    data = np.asarray(result)
    if data.shape == (84, 2100):
        data = data.T
    elif data.shape != (2100, 84):
        raise ValueError('Unexpected YOLO output shape: %s' % (data.shape,))
    h, w = shape[:2]
    boxes, scores = [], []
    for row in data:
        score = float(row[4])
        if not np.isfinite(score) or score < threshold:
            continue
        cx, cy, bw, bh = (float(v) for v in row[:4])
        if not all(np.isfinite(v) for v in (cx, cy, bw, bh)):
            continue
        x1, y1 = (cx-bw/2-left)/scale, (cy-bh/2-top)/scale
        x2, y2 = (cx+bw/2-left)/scale, (cy+bh/2-top)/scale
        x1, y1 = max(0, min(w, x1)), max(0, min(h, y1))
        x2, y2 = max(0, min(w, x2)), max(0, min(h, y2))
        if x2 <= x1 or y2 <= y1:
            continue
        boxes.append([int(x1), int(y1), max(1, int(x2-x1)), max(1, int(y2-y1))])
        scores.append(score)
    if not boxes:
        return []
    indices = cv2.dnn.NMSBoxes(boxes, scores, threshold, 0.45)
    return [{'class_id': 0, 'class': 'person', 'confidence': round(scores[int(i)], 4),
             'bbox': boxes[int(i)]} for i in np.asarray(indices).reshape(-1)]


def run(model_dir, threads, confidence):
    net = ncnn.Net()
    net.opt.num_threads = threads
    net.opt.use_vulkan_compute = False
    path = Path(model_dir)
    if net.load_param(str(path / 'model.ncnn.param')) != 0:
        raise RuntimeError('NCNN param load failed')
    if net.load_model(str(path / 'model.ncnn.bin')) != 0:
        raise RuntimeError('NCNN weights load failed')
    for line in sys.stdin:
        try:
            request = json.loads(line)
            raw = base64.b64decode(request['jpeg_base64'], validate=True)
            frame = cv2.imdecode(np.frombuffer(raw, dtype=np.uint8), cv2.IMREAD_COLOR)
            if frame is None:
                raise RuntimeError('JPEG decode failed')
            tensor, scale, left, top = letterbox(frame)
            start = time.perf_counter()
            with net.create_extractor() as extractor:
                extractor.input('in0', ncnn.Mat(tensor))
                status, output = extractor.extract('out0')
                if status != 0:
                    raise RuntimeError('NCNN inference failed: %s' % status)
                data = np.array(output)
            inference_ms = (time.perf_counter() - start) * 1000
            detections = decode_person(data, frame.shape, scale, left, top, confidence)
            answer = {'status': 'SUCCEEDED', 'model': 'yolo26n_ncnn',
                      'image_width': frame.shape[1], 'image_height': frame.shape[0],
                      'inference_ms': round(inference_ms, 2),
                      'person_count': len(detections), 'detections': detections}
        except Exception as exc:
            answer = {'status': 'FAILED', 'error': str(exc)}
        print(json.dumps(answer, separators=(',', ':')), flush=True)


def main():
    parser = argparse.ArgumentParser()
    parser.add_argument('--model-dir', required=True)
    parser.add_argument('--threads', type=int, default=2)
    parser.add_argument('--confidence', type=float, default=0.35)
    args = parser.parse_args()
    if not 1 <= args.threads <= 4 or not 0 < args.confidence < 1:
        parser.error('Invalid threads or confidence')
    run(args.model_dir, args.threads, args.confidence)


if __name__ == '__main__':
    main()
