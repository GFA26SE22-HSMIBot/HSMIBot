#!/usr/bin/env python3
"""Persistent SCRFD-500M inference over newline-delimited JSON stdin/stdout.

With --quality each face also carries a capture-quality assessment (size, sharpness, light,
pose) for evidence selection. This is detection only: no embedding, gallery or identity.
"""
import argparse
import base64
import json
import sys
import time
from pathlib import Path

import cv2
import numpy as np

sys.path.insert(0, str(Path(__file__).resolve().parent))
import face_image_quality as fq  # noqa: E402


def preprocess(image, size):
    """Top-left letterbox using the SCRFD normalization from InsightFace."""
    height, width = image.shape[:2]
    scale = min(size / width, size / height)
    scaled_w = round(width * scale)
    scaled_h = round(height * scale)
    canvas = np.zeros((size, size, 3), dtype=np.uint8)
    canvas[:scaled_h, :scaled_w] = cv2.resize(image, (scaled_w, scaled_h))
    blob = cv2.dnn.blobFromImage(
        canvas, scalefactor=1.0 / 128.0, size=(size, size),
        mean=(127.5, 127.5, 127.5), swapRB=True, crop=False,
    )
    return blob, scale


def decode_faces(outputs, shape, scale, size, threshold):
    """Decode SCRFD-500M scores, distance boxes and five-point landmarks."""
    if len(outputs) != 9:
        raise ValueError('Expected 9 SCRFD tensors, got %d' % len(outputs))
    image_h, image_w = shape[:2]
    boxes, scores, landmarks = [], [], []
    for level, stride in enumerate((8, 16, 32)):
        grid = size // stride
        count = grid * grid * 2
        score = np.asarray(outputs[level]).reshape(-1)
        distances = np.asarray(outputs[level + 3]).reshape(-1, 4)
        keypoints = np.asarray(outputs[level + 6]).reshape(-1, 10)
        if score.shape[0] != count or distances.shape[0] != count or keypoints.shape[0] != count:
            raise RuntimeError('Invalid SCRFD output shape at stride %d' % stride)
        ys, xs = np.mgrid[0:grid, 0:grid]
        anchors = np.stack((xs, ys), axis=-1).reshape(-1, 2)
        anchors = np.repeat(anchors, 2, axis=0).astype(np.float32) * stride
        for i in np.where(np.isfinite(score) & (score >= threshold))[0]:
            cx, cy = anchors[i]
            left, top, right, bottom = distances[i] * stride
            coords = np.array([(cx-left)/scale, (cy-top)/scale,
                               (cx+right)/scale, (cy+bottom)/scale])
            if not np.all(np.isfinite(coords)):
                continue
            x1, y1, x2, y2 = coords
            x1, x2 = np.clip([x1, x2], 0, image_w)
            y1, y2 = np.clip([y1, y2], 0, image_h)
            if x2 <= x1 or y2 <= y1:
                continue
            bbox = [int(x1), int(y1), max(1, int(x2-x1)), max(1, int(y2-y1))]
            # Ensure rounded bbox never protrudes beyond the image boundary.
            bbox[2] = min(bbox[2], image_w - bbox[0])
            bbox[3] = min(bbox[3], image_h - bbox[1])
            if bbox[2] <= 0 or bbox[3] <= 0:
                continue
            face_points = keypoints[i].reshape(5, 2) * stride + anchors[i]
            face_points = face_points / scale
            if not np.all(np.isfinite(face_points)):
                continue
            face_points[:, 0] = np.clip(face_points[:, 0], 0, image_w)
            face_points[:, 1] = np.clip(face_points[:, 1], 0, image_h)
            boxes.append(bbox)
            scores.append(float(score[i]))
            landmarks.append([[round(float(x), 2), round(float(y), 2)]
                              for x, y in face_points])
    if not boxes:
        return []
    kept = cv2.dnn.NMSBoxes(boxes, scores, threshold, 0.4)
    ids = sorted((int(x) for x in np.asarray(kept).reshape(-1)),
                 key=lambda i: scores[i], reverse=True)[:100]
    return [{'class_id': 0, 'class': 'face',
             'confidence': round(scores[i], 4),
             'bbox': boxes[i], 'landmarks': landmarks[i]} for i in ids]


def annotate_quality(image, faces, policy):
    """Attach a quality assessment to each face; an unmeasurable face gets None, never a guess."""
    for face in faces:
        try:
            face['quality'] = fq.assess_face(image, face, policy)
        except (ValueError, cv2.error):
            face['quality'] = None
    return faces


def evidence_policy(min_face_px, min_sharpness):
    """Relaxed thresholds: the Backend re-detects on the full image, so keep distant faces usable."""
    return fq.FaceImagePolicy(min_width=min_face_px, min_height=min_face_px, min_confidence=0.5,
                              margin=2, min_sharpness=min_sharpness, min_brightness=40.0,
                              max_brightness=220.0, min_contrast=10.0, max_yaw_ratio=0.5,
                              max_roll_deg=35.0, target_face_px=112, target_sharpness=150.0)


def run(model_path, threads, confidence, input_size, policy=None):
    import onnxruntime as ort

    options = ort.SessionOptions()
    options.intra_op_num_threads = threads
    options.inter_op_num_threads = 1
    session = ort.InferenceSession(model_path, sess_options=options,
                                   providers=['CPUExecutionProvider'])
    if session.get_providers()[0] != 'CPUExecutionProvider':
        raise RuntimeError('SCRFD must use CPUExecutionProvider')
    input_name = session.get_inputs()[0].name
    # Never write any startup messages to stdout: it is a JSON IPC protocol.
    for line in sys.stdin:
        try:
            request = json.loads(line)
            raw = base64.b64decode(request['jpeg_base64'], validate=True)
            image = cv2.imdecode(np.frombuffer(raw, dtype=np.uint8), cv2.IMREAD_COLOR)
            if image is None:
                raise RuntimeError('Face JPEG decode failed')
            blob, scale = preprocess(image, input_size)
            started = time.perf_counter()
            outputs = session.run(None, {input_name: blob})
            inference_ms = (time.perf_counter() - started) * 1000
            faces = decode_faces(outputs, image.shape, scale, input_size, confidence)
            if policy is not None:
                annotate_quality(image, faces, policy)
            answer = {
                'status': 'SUCCEEDED', 'model': 'scrfd_500m',
                'image_width': int(image.shape[1]), 'image_height': int(image.shape[0]),
                'inference_ms': round(inference_ms, 2),
                'face_count': len(faces), 'detections': faces,
            }
        except Exception as exc:
            answer = {'status': 'FAILED', 'error': str(exc)}
        print(json.dumps(answer, separators=(',', ':')), flush=True)


def main():
    parser = argparse.ArgumentParser()
    parser.add_argument('--model', required=True)
    parser.add_argument('--threads', type=int, default=2)
    parser.add_argument('--confidence', type=float, default=0.5)
    parser.add_argument('--input-size', type=int, choices=(320, 640), default=320)
    parser.add_argument('--quality', action='store_true',
                        help='Attach per-face capture quality (evidence selection only)')
    parser.add_argument('--quality-min-face-px', type=int, default=24)
    parser.add_argument('--quality-min-sharpness', type=float, default=15.0)
    args = parser.parse_args()
    if not 1 <= args.threads <= 4 or not 0 < args.confidence < 1:
        parser.error('Invalid SCRFD configuration')
    policy = None
    if args.quality:
        try:
            policy = evidence_policy(args.quality_min_face_px, args.quality_min_sharpness)
        except ValueError as exc:
            parser.error(str(exc))
    run(args.model, args.threads, args.confidence, args.input_size, policy)


if __name__ == '__main__':
    main()
