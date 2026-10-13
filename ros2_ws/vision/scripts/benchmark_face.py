"""Benchmark SCRFD face detection on a real camera image."""

import argparse
import json
import time
from pathlib import Path

import cv2
import numpy as np
import onnxruntime as ort


MODEL = Path(
    "/home/ubuntu/ros2_ws/vision/models/face/"
    "scrfd_500m/scrfd_500m.onnx"
)

OUTPUT = Path(
    "/home/ubuntu/ros2_ws/vision/benchmarks/"
    "face_detection.jpg"
)


def preprocess(image, size=640):
    h, w = image.shape[:2]
    scale = min(size / w, size / h)

    new_w = round(w * scale)
    new_h = round(h * scale)

    resized = cv2.resize(image, (new_w, new_h))
    canvas = np.zeros((size, size, 3), dtype=np.uint8)
    canvas[:new_h, :new_w] = resized

    blob = cv2.dnn.blobFromImage(
        canvas,
        scalefactor=1.0 / 128.0,
        size=(size, size),
        mean=(127.5, 127.5, 127.5),
        swapRB=True,
        crop=False,
    )

    return blob, scale


def decode(outputs, image_shape, scale, input_size=640, threshold=0.5):
    height, width = image_shape[:2]
    boxes = []
    confidences = []

    for level, stride in enumerate((8, 16, 32)):
        scores = outputs[level].reshape(-1)
        distances = outputs[level + 3].reshape(-1, 4)

        grid_size = input_size // stride

        grid_y, grid_x = np.mgrid[
            0:grid_size, 0:grid_size
        ]

        centers = np.stack(
            [grid_x, grid_y], axis=-1
        ).reshape(-1, 2)

        centers = np.repeat(centers, 2, axis=0)
        centers = centers.astype(np.float32) * stride

        expected = len(centers)

        if len(scores) != expected:
            raise RuntimeError(
                f"Unexpected SCRFD output at stride {stride}: "
                f"{len(scores)} scores, expected {expected}"
            )

        selected = np.where(scores >= threshold)[0]

        for idx in selected:
            left, top, right, bottom = (
                distances[idx] * stride
            )

            cx, cy = centers[idx]

            x1 = max(0, (cx - left) / scale)
            y1 = max(0, (cy - top) / scale)
            x2 = min(width, (cx + right) / scale)
            y2 = min(height, (cy + bottom) / scale)

            x1 = min(width, x1)
            y1 = min(height, y1)
            x2 = max(0, x2)
            y2 = max(0, y2)

            if x2 <= x1 or y2 <= y1:
                continue

            boxes.append([
                int(x1),
                int(y1),
                max(1, int(x2 - x1)),
                max(1, int(y2 - y1)),
            ])

            confidences.append(float(scores[idx]))

    if not boxes:
        return []

    kept = cv2.dnn.NMSBoxes(
        boxes,
        confidences,
        score_threshold=threshold,
        nms_threshold=0.4,
    )

    detections = []

    for index in np.asarray(kept).reshape(-1):
        i = int(index)

        detections.append({
            "class": "face",
            "confidence": round(confidences[i], 4),
            "bbox": boxes[i],
        })

    detections.sort(
        key=lambda item: item["confidence"],
        reverse=True,
    )

    return detections


def main():
    parser = argparse.ArgumentParser()

    parser.add_argument("--image", required=True)
    parser.add_argument("--runs", type=int, default=10)
    parser.add_argument("--threads", type=int, default=2)
    parser.add_argument("--confidence", type=float, default=0.5)

    parser.add_argument('--input-size', type=int, choices=(320, 640), default=640)
    args = parser.parse_args()

    if args.runs < 1 or args.threads < 1:
        parser.error("--runs and --threads must be positive")

    if not 0 < args.confidence <= 1:
        parser.error("--confidence must be in (0, 1]")

    image = cv2.imread(args.image)

    if image is None:
        raise RuntimeError("Cannot read camera image")

    blob, scale = preprocess(image, size=args.input_size)

    options = ort.SessionOptions()
    options.intra_op_num_threads = args.threads
    options.inter_op_num_threads = 1
    options.graph_optimization_level = (
        ort.GraphOptimizationLevel.ORT_ENABLE_ALL
    )

    session = ort.InferenceSession(
        str(MODEL),
        sess_options=options,
        providers=["CPUExecutionProvider"],
    )

    input_name = session.get_inputs()[0].name

    times = []
    outputs = None

    # First iteration warms up ONNX Runtime.
    for run in range(args.runs + 1):
        started = time.perf_counter()

        outputs = session.run(
            None,
            {input_name: blob},
        )

        elapsed_ms = (
            time.perf_counter() - started
        ) * 1000

        if run > 0:
            times.append(elapsed_ms)

    detections = decode(
        outputs,
        image.shape,
        scale,
        input_size=args.input_size,
        threshold=args.confidence,
    )

    annotated = image.copy()

    for detection in detections:
        x, y, w, h = detection["bbox"]

        cv2.rectangle(
            annotated,
            (x, y),
            (x + w, y + h),
            (0, 255, 0),
            2,
        )

        cv2.putText(
            annotated,
            f"face {detection['confidence']:.2f}",
            (x, max(18, y - 8)),
            cv2.FONT_HERSHEY_SIMPLEX,
            0.55,
            (0, 255, 0),
            2,
        )

    OUTPUT.parent.mkdir(parents=True, exist_ok=True)

    output_path = OUTPUT.with_name(f'face_detection_{args.input_size}.jpg')
    if not cv2.imwrite(str(output_path), annotated):
        raise RuntimeError("Cannot save annotated image")

    report = {
        "model": "scrfd_500m",
        "provider": session.get_providers(),
        "threads": args.threads,
        "image_shape": list(image.shape),
        "model_input_shape": list(blob.shape),
        "runs": args.runs,
        "mean_inference_ms": round(float(np.mean(times)), 2),
        "p95_inference_ms": round(
            float(np.percentile(times, 95)), 2
        ),
        "face_count": len(detections),
        "detections": detections,
        "annotated_image": str(output_path),
    }

    print(json.dumps(report, indent=2))


if __name__ == "__main__":
    main()
