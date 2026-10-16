"""Benchmark YOLO26n NCNN person detection using a real image."""

import argparse
import json
import time
from pathlib import Path

import cv2
import ncnn
import numpy as np


MODEL_DIR = Path(
    "/home/ubuntu/ros2_ws/vision/models/person/"
    "yolo26n_ncnn_model"
)


def preprocess(image, size=320):
    """Letterbox BGR image and prepare normalized RGB CHW input."""
    height, width = image.shape[:2]
    scale = min(size / width, size / height)

    new_width = round(width * scale)
    new_height = round(height * scale)

    resized = cv2.resize(image, (new_width, new_height))

    pad_left = (size - new_width) // 2
    pad_top = (size - new_height) // 2

    canvas = np.full((size, size, 3), 114, dtype=np.uint8)
    canvas[
        pad_top:pad_top + new_height,
        pad_left:pad_left + new_width,
    ] = resized

    rgb = cv2.cvtColor(canvas, cv2.COLOR_BGR2RGB)

    tensor = np.ascontiguousarray(
        rgb.transpose(2, 0, 1).astype(np.float32) / 255.0
    )

    return tensor, scale, pad_left, pad_top


def decode_person(output, image_shape, scale, pad_left, pad_top):
    """Decode YOLO26 boxes, then apply person-class NMS."""
    predictions = np.asarray(output)

    if predictions.shape == (84, 2100):
        predictions = predictions.T
    elif predictions.shape != (2100, 84):
        raise RuntimeError(
            f"Unexpected YOLO output shape: {predictions.shape}"
        )

    height, width = image_shape[:2]
    boxes = []
    scores = []

    for prediction in predictions:
        score = float(prediction[4])  # COCO class 0: person

        if score < 0.35:
            continue

        cx, cy, bw, bh = map(float, prediction[:4])

        x1 = (cx - bw / 2 - pad_left) / scale
        y1 = (cy - bh / 2 - pad_top) / scale
        x2 = (cx + bw / 2 - pad_left) / scale
        y2 = (cy + bh / 2 - pad_top) / scale

        x1 = max(0, min(width, x1))
        y1 = max(0, min(height, y1))
        x2 = max(0, min(width, x2))
        y2 = max(0, min(height, y2))

        if x2 <= x1 or y2 <= y1:
            continue

        boxes.append([
            int(x1), int(y1),
            int(x2 - x1), int(y2 - y1),
        ])
        scores.append(score)

    if not boxes:
        return []

    indices = cv2.dnn.NMSBoxes(
        boxes, scores, score_threshold=0.35, nms_threshold=0.45
    )

    detections = []

    for index in np.asarray(indices).reshape(-1):
        detections.append({
            "class": "person",
            "confidence": round(scores[int(index)], 4),
            "bbox": boxes[int(index)],
        })

    return detections


def main():
    parser = argparse.ArgumentParser()
    parser.add_argument("--image", required=True)
    parser.add_argument("--runs", type=int, default=10)
    parser.add_argument("--threads", type=int, default=2)
    args = parser.parse_args()

    if args.runs < 1 or args.threads < 1:
        parser.error("--runs and --threads must be positive")

    image = cv2.imread(args.image)
    if image is None:
        raise SystemExit(f"Cannot read image: {args.image}")

    tensor, scale, left, top = preprocess(image)

    net = ncnn.Net()
    net.opt.num_threads = args.threads
    net.opt.use_vulkan_compute = False

    if net.load_param(str(MODEL_DIR / "model.ncnn.param")) != 0:
        raise SystemExit("Failed to load NCNN param")

    if net.load_model(str(MODEL_DIR / "model.ncnn.bin")) != 0:
        raise SystemExit("Failed to load NCNN weights")

    times = []
    output = None

    for index in range(args.runs + 1):
        start = time.perf_counter()

        with net.create_extractor() as extractor:
            extractor.input("in0", ncnn.Mat(tensor))
            status, result = extractor.extract("out0")

            if status != 0:
                raise RuntimeError(
                    f"NCNN inference failed: {status}"
                )

            output = np.array(result)

        elapsed = (time.perf_counter() - start) * 1000

        if index > 0:  # Exclude warmup inference
            times.append(elapsed)

    detections = decode_person(
        output, image.shape, scale, left, top
    )

    output_path = Path(
        "/home/ubuntu/ros2_ws/vision/benchmarks/"
        "person_detection.jpg"
    )

    annotated = image.copy()

    for detection in detections:
        x, y, w, h = detection["bbox"]
        cv2.rectangle(
            annotated, (x, y), (x + w, y + h),
            (0, 255, 0), 2
        )
        cv2.putText(
            annotated,
            f"person {detection['confidence']:.2f}",
            (x, max(20, y - 6)),
            cv2.FONT_HERSHEY_SIMPLEX,
            0.5, (0, 255, 0), 1
        )

    output_path.parent.mkdir(parents=True, exist_ok=True)

    if not cv2.imwrite(str(output_path), annotated):
        raise RuntimeError("Could not save annotated image")

    print(json.dumps({
        "model": "yolo26n_ncnn",
        "threads": args.threads,
        "input_shape": list(image.shape),
        "raw_output_shape": list(np.asarray(output).shape),
        "runs": len(times),
        "mean_inference_ms": round(float(np.mean(times)), 2),
        "p95_inference_ms": round(float(np.percentile(times, 95)), 2),
        "detections": detections,
        "annotated_image": str(output_path),
    }, indent=2))


if __name__ == "__main__":
    main()
