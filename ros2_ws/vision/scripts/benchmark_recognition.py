"""Benchmark SCRFD alignment + MobileFaceNet (ArcFace-style) embeddings.

Uses only the existing Vision venv; does not run or modify ROS 2 nodes.
Outputs metadata, never raw biometric embeddings.
"""
from __future__ import annotations

import argparse
import json
import time
from pathlib import Path

import cv2
import numpy as np
import onnxruntime as ort

VISION = Path('/home/ubuntu/ros2_ws/vision')
FACE_MODEL = VISION / 'models/face/scrfd_500m/scrfd_500m.onnx'
RECO_MODEL = VISION / 'models/face/recognition/w600k_mbf.onnx'
BENCHMARKS = VISION / 'benchmarks'

# Standard ArcFace five-point 112x112 reference, in [left eye, right eye,
# nose, left mouth, right mouth] order.
ARCFACE_TEMPLATE = np.array([
    [38.2946, 51.6963],
    [73.5318, 51.5014],
    [56.0252, 71.7366],
    [41.5493, 92.3655],
    [70.7299, 92.2041],
], dtype=np.float32)


def session(path: Path, threads: int) -> ort.InferenceSession:
    if not path.is_file():
        raise FileNotFoundError(f'Missing model: {path}')
    options = ort.SessionOptions()
    options.intra_op_num_threads = threads
    options.inter_op_num_threads = 1
    options.graph_optimization_level = ort.GraphOptimizationLevel.ORT_ENABLE_ALL
    # SCRFD ONNX exports static-looking output metadata despite dynamic input.
    # Runtime errors are still raised even with warning log messages hidden.
    options.log_severity_level = 3
    sess = ort.InferenceSession(
        str(path), sess_options=options, providers=['CPUExecutionProvider']
    )
    if sess.get_providers() != ['CPUExecutionProvider']:
        raise RuntimeError(f'Unexpected providers: {sess.get_providers()}')
    return sess


def detect_faces(image: np.ndarray, detector: ort.InferenceSession,
                 input_size: int, threshold: float) -> tuple[list[dict], float]:
    image_h, image_w = image.shape[:2]
    scale = min(input_size / image_w, input_size / image_h)
    new_w = round(image_w * scale)
    new_h = round(image_h * scale)
    padded = np.zeros((input_size, input_size, 3), dtype=np.uint8)
    padded[:new_h, :new_w] = cv2.resize(image, (new_w, new_h))
    blob = cv2.dnn.blobFromImage(
        padded, 1.0 / 128.0, (input_size, input_size),
        (127.5, 127.5, 127.5), swapRB=True, crop=False
    )
    started = time.perf_counter()
    outputs = detector.run(None, {detector.get_inputs()[0].name: blob})
    inference_ms = (time.perf_counter() - started) * 1000

    boxes, scores, landmarks = [], [], []
    for level, stride in enumerate((8, 16, 32)):
        level_scores = np.asarray(outputs[level]).reshape(-1)
        distances = np.asarray(outputs[level + 3]).reshape(-1, 4)
        landmark_distances = np.asarray(outputs[level + 6]).reshape(-1, 5, 2)
        grid_y, grid_x = np.mgrid[0:input_size // stride, 0:input_size // stride]
        anchors = np.stack((grid_x, grid_y), axis=-1).reshape(-1, 2)
        anchors = np.repeat(anchors, 2, axis=0).astype(np.float32) * stride
        if not (len(level_scores) == len(distances) ==
                len(landmark_distances) == len(anchors)):
            raise RuntimeError(f'SCRFD anchor/output mismatch at stride {stride}')
        for index in np.flatnonzero(level_scores >= threshold):
            center_x, center_y = anchors[index]
            left, top, right, bottom = distances[index] * stride
            x1 = float(np.clip((center_x - left) / scale, 0, image_w))
            y1 = float(np.clip((center_y - top) / scale, 0, image_h))
            x2 = float(np.clip((center_x + right) / scale, 0, image_w))
            y2 = float(np.clip((center_y + bottom) / scale, 0, image_h))
            if x2 <= x1 or y2 <= y1:
                continue
            points = (anchors[index] + landmark_distances[index] * stride) / scale
            if not np.isfinite(points).all():
                continue
            boxes.append([int(x1), int(y1), max(1, int(x2-x1)), max(1, int(y2-y1))])
            scores.append(float(level_scores[index]))
            landmarks.append(points.astype(np.float32))

    if not boxes:
        return [], inference_ms
    kept = cv2.dnn.NMSBoxes(boxes, scores, threshold, 0.4)
    detections = [
        {'confidence': scores[i], 'bbox': boxes[i], 'landmarks': landmarks[i]}
        for i in (int(j) for j in np.asarray(kept).reshape(-1))
    ]
    return sorted(detections, key=lambda face: face['confidence'], reverse=True), inference_ms


def align_face(image: np.ndarray, landmarks: np.ndarray) -> np.ndarray:
    if landmarks.shape != (5, 2) or not np.isfinite(landmarks).all():
        raise RuntimeError('Invalid SCRFD five-point landmarks')
    affine, _ = cv2.estimateAffinePartial2D(
        landmarks, ARCFACE_TEMPLATE, method=cv2.LMEDS
    )
    if affine is None or not np.isfinite(affine).all():
        raise RuntimeError('Could not align face')
    return cv2.warpAffine(
        image, affine, (112, 112), flags=cv2.INTER_LINEAR,
        borderMode=cv2.BORDER_CONSTANT, borderValue=(0, 0, 0)
    )


def embed(aligned_bgr: np.ndarray, recognizer: ort.InferenceSession,
          runs: int) -> tuple[np.ndarray, list[float]]:
    blob = cv2.dnn.blobFromImage(
        aligned_bgr, 1.0 / 127.5, (112, 112),
        (127.5, 127.5, 127.5), swapRB=True, crop=False
    )
    input_info = recognizer.get_inputs()[0]
    if len(input_info.shape) != 4 or input_info.shape[1:] != [3, 112, 112]:
        raise RuntimeError(f'Unexpected recognition input: {input_info.shape}')
    times = []
    output = None
    for i in range(runs + 2):  # Two warmup iterations.
        started = time.perf_counter()
        output = recognizer.run(None, {input_info.name: blob})[0]
        elapsed = (time.perf_counter() - started) * 1000.0
        if i >= 2:
            times.append(elapsed)
    vector = np.asarray(output).reshape(-1).astype(np.float32)
    if vector.size != 512 or not np.isfinite(vector).all():
        raise RuntimeError(f'Invalid recognition embedding ({vector.size} elements)')
    magnitude = float(np.linalg.norm(vector))
    if magnitude <= 1e-12:
        raise RuntimeError('Recognition model returned zero-norm embedding')
    return vector / magnitude, times


def process_image(path: Path, detector: ort.InferenceSession,
                  recognizer: ort.InferenceSession, args: argparse.Namespace,
                  name: str) -> tuple[dict, np.ndarray | None]:
    image = cv2.imread(str(path))
    if image is None:
        raise FileNotFoundError(f'Cannot read image: {path}')
    faces, detector_ms = detect_faces(
        image, detector, args.face_input_size, args.face_confidence
    )
    report = {
        'image': str(path), 'image_shape': list(image.shape),
        'scrfd_inference_ms': round(detector_ms, 2),
        'face_count': len(faces),
    }
    if not faces:
        report['status'] = 'NO_FACE'
        report['message'] = 'No qualifying face; no recognition attempted'
        return report, None

    face = faces[0]  # Select highest-confidence face; no identity claims.
    x, y, w, h = face['bbox']
    report['selected_face'] = {
        'confidence': round(face['confidence'], 4), 'bbox': face['bbox'],
        'landmarks': np.round(face['landmarks'], 2).tolist(),
    }
    report['quality_note'] = (
        'LOW_RESOLUTION: do not use for reliable enrollment/identity decisions'
        if w < 60 or h < 60 else 'SIZE_CHECK_PASSED: other quality checks still required'
    )
    aligned = align_face(image, face['landmarks'])
    BENCHMARKS.mkdir(parents=True, exist_ok=True)
    aligned_path = BENCHMARKS / f'{name}_aligned_face.jpg'
    if not cv2.imwrite(str(aligned_path), aligned):
        raise RuntimeError(f'Failed saving aligned face: {aligned_path}')
    embedding, times = embed(aligned, recognizer, args.runs)
    report.update({
        'status': 'EMBEDDING_CREATED',
        'embedding_dimensions': int(embedding.size),
        'normalized_embedding_norm': round(float(np.linalg.norm(embedding)), 4),
        'recognition_mean_ms': round(float(np.mean(times)), 2),
        'recognition_p95_ms': round(float(np.percentile(times, 95)), 2),
        'aligned_face': str(aligned_path),
    })
    return report, embedding


def main() -> None:
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument('--image', type=Path, required=True)
    parser.add_argument('--compare-image', type=Path)
    parser.add_argument('--runs', type=int, default=20)
    parser.add_argument('--threads', type=int, default=2)
    parser.add_argument('--face-input-size', type=int, choices=(320, 640), default=320)
    parser.add_argument('--face-confidence', type=float, default=0.5)
    args = parser.parse_args()
    if args.runs < 1 or args.threads < 1:
        parser.error('--runs and --threads must be positive')
    if not (0 < args.face_confidence <= 1):
        parser.error('--face-confidence must be within (0, 1]')

    detector = session(FACE_MODEL, args.threads)
    recognizer = session(RECO_MODEL, args.threads)
    primary, embedding_a = process_image(
        args.image, detector, recognizer, args, 'recognition_primary'
    )
    results = {
        'detector': 'scrfd_500m', 'recognizer': 'w600k_mbf',
        'cpu_threads_per_session': args.threads,
        'face_input_size': args.face_input_size,
        'recognizer_input_size': [112, 112],
        'primary': primary,
        'warning': 'An embedding is NOT a verified identity or an enrollment record',
    }
    if args.compare_image is not None:
        secondary, embedding_b = process_image(
            args.compare_image, detector, recognizer, args, 'recognition_compare'
        )
        results['comparison'] = secondary
        if embedding_a is not None and embedding_b is not None:
            results['cosine_similarity'] = round(
                float(np.dot(embedding_a, embedding_b)), 4
            )
            results['similarity_warning'] = (
                'Do not decide KNOWN/UNKNOWN from an uncalibrated similarity score'
            )
    print(json.dumps(results, indent=2, ensure_ascii=False))


if __name__ == '__main__':
    main()
