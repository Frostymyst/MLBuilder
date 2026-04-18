"""
Integrated turret automation runner.

Runs live camera inference with MLBuilder and calls extinguish_fire()
on the highest-confidence detection each time the cooldown expires.

Usage:
    python TurretAutomation/run.py <model.tflite> [options]

Examples:
    python TurretAutomation/run.py yolo11n_saved_model/yolo11n_float32.tflite --video 1
    python TurretAutomation/run.py model.tflite --video 0 --nms --mavlink tcp:127.0.0.1:5760
"""

import sys
import time
import argparse
from pathlib import Path

import cv2

# Global run mode switch requested by user.
# True: print dry-run bbox lines only.
# False: execute Automated_Spray using detected bbox coordinates.
ISDRY = True

# Make sure the repo root is on the path so MLBuilder is importable
ROOT = Path(__file__).resolve().parent.parent
sys.path.insert(0, str(ROOT))

import Automated_Spray as spray
from MLBuilder.model.tflite.tflitemodel import TFLiteModel


def sanitize_bbox(bbox, frame_w, frame_h):
    (x_min, y_min), (x_max, y_max) = bbox

    x_min = int(max(0, min(frame_w - 1, x_min)))
    x_max = int(max(0, min(frame_w - 1, x_max)))
    y_min = int(max(0, min(frame_h - 1, y_min)))
    y_max = int(max(0, min(frame_h - 1, y_max)))

    if x_max <= x_min or y_max <= y_min:
        return None

    return (x_min, y_min), (x_max, y_max)


def is_circle_like(
    frame,
    bbox,
    max_aspect_error=0.60,
    min_circularity=0.45,
    max_vertices=16,
    min_fill_ratio=0.08,
    max_fill_ratio=0.98,
    min_enclosing_ratio=0.40,
):
    (x_min, y_min), (x_max, y_max) = bbox
    w = x_max - x_min
    h = y_max - y_min

    if w < 12 or h < 12:
        return False

    # Quick shape gate: circles should have roughly square boxes.
    aspect = w / h
    if abs(aspect - 1.0) > max_aspect_error:
        return False

    roi = frame[y_min:y_max, x_min:x_max]
    if roi.size == 0:
        return False

    gray = cv2.cvtColor(roi, cv2.COLOR_BGR2GRAY)
    gray = cv2.GaussianBlur(gray, (5, 5), 0)
    _, th = cv2.threshold(gray, 0, 255, cv2.THRESH_BINARY + cv2.THRESH_OTSU)

    contours, _ = cv2.findContours(th, cv2.RETR_EXTERNAL, cv2.CHAIN_APPROX_SIMPLE)
    if not contours:
        return False

    # Select the most circle-like contour instead of always taking the largest contour.
    roi_area = float(w * h)
    best_score = -1.0
    best_metrics = None

    for c in contours:
        area = cv2.contourArea(c)
        if area < 0.005 * roi_area:
            continue

        perim = cv2.arcLength(c, True)
        if area <= 0 or perim <= 0:
            continue

        approx = cv2.approxPolyDP(c, 0.03 * perim, True)
        if len(approx) <= 3 or len(approx) > max_vertices:
            continue

        fill_ratio = area / roi_area
        if fill_ratio < min_fill_ratio or fill_ratio > max_fill_ratio:
            continue

        (_, _), radius = cv2.minEnclosingCircle(c)
        if radius <= 0:
            continue
        enclosing_ratio = area / (3.14159265 * radius * radius)
        circularity = (4.0 * 3.14159265 * area) / (perim * perim)

        score = circularity * enclosing_ratio
        if score > best_score:
            best_score = score
            best_metrics = (circularity, enclosing_ratio)

    if best_metrics is None:
        return False

    circularity, enclosing_ratio = best_metrics
    return circularity >= min_circularity and enclosing_ratio >= min_enclosing_ratio


def center_distance_norm(bbox, frame_w, frame_h):
    (x_min, y_min), (x_max, y_max) = bbox
    cx = (x_min + x_max) / 2.0
    cy = (y_min + y_max) / 2.0

    frame_cx = frame_w / 2.0
    frame_cy = frame_h / 2.0

    dx = cx - frame_cx
    dy = cy - frame_cy
    dist = (dx * dx + dy * dy) ** 0.5
    max_dist = ((frame_cx * frame_cx) + (frame_cy * frame_cy)) ** 0.5
    return dist / max_dist if max_dist > 0 else 1.0


def main():
    parser = argparse.ArgumentParser(
        prog="turret_run",
        description="Live inference + turret fire control"
    )
    parser.add_argument("model", help="Path to .tflite model", type=str)
    parser.add_argument(
        "--video", "-v",
        help="Camera index or stream URL (default: 0)",
        type=str, default="0",
    )
    parser.add_argument(
        "--nms", "-n",
        help="Apply NMS post-processing (matches tf_live_infrence.py behavior)",
        action="store_false",
    )
    parser.add_argument(
        "--confidence", "-c",
        help="Minimum detection confidence (default: 0.25)",
        type=float, default=0.25,
    )
    parser.add_argument(
        "--mavlink", "-m",
        help="MAVLink connection string (default: tcp:127.0.0.1:5760)",
        type=str, default="tcp:127.0.0.1:5760",
    )
    parser.add_argument(
        "--cooldown",
        help="Seconds to wait between fire commands (default: 5)",
        type=float, default=5.0,
    )
    parser.add_argument(
        "--dry-run",
        help="Show detections without connecting to MAVLink or firing",
        action="store_true",
    )
    parser.add_argument(
        "--circle-max-aspect-error",
        help="How far bbox aspect ratio may deviate from 1.0 (default: 0.60)",
        type=float,
        default=0.60,
    )
    parser.add_argument(
        "--circle-min-circularity",
        help="Minimum contour circularity in bbox ROI (default: 0.45)",
        type=float,
        default=0.45,
    )
    parser.add_argument(
        "--circle-max-vertices",
        help="Reject contours with more than this many simplified vertices (default: 16)",
        type=int,
        default=16,
    )
    parser.add_argument(
        "--circle-min-fill-ratio",
        help="Minimum contour area divided by bbox area (default: 0.08)",
        type=float,
        default=0.08,
    )
    parser.add_argument(
        "--circle-max-fill-ratio",
        help="Maximum contour area divided by bbox area (default: 0.98). Squares tend to be near 1.0",
        type=float,
        default=0.98,
    )
    parser.add_argument(
        "--circle-min-enclosing-ratio",
        help="Minimum contour area divided by minimum enclosing circle area (default: 0.40)",
        type=float,
        default=0.40,
    )
    parser.add_argument(
        "--center-bias",
        help="How strongly to favor targets near frame center (default: 0.0)",
        type=float,
        default=0.0,
    )
    parser.add_argument(
        "--max-center-distance",
        help="Do not fire if target is farther than this normalized center distance (default: 1.0)",
        type=float,
        default=1.0,
    )
    args = parser.parse_args()

    if args.dry_run != ISDRY:
        print(f"Note: --dry-run argument ignored, using ISDRY={ISDRY}")

    dry_mode = ISDRY

    try:
        video_source = int(args.video)
    except ValueError:
        video_source = args.video

    # Connect to MAVLink unless in dry mode.
    if not dry_mode:
        print(f"Connecting to MAVLink at {args.mavlink} ...")
        spray.init_mavlink(args.mavlink)
    else:
        print("Dry-run mode: MAVLink not connected, fire commands will be skipped.")

    # Load model
    print(f"Loading model: {args.model}")
    model = TFLiteModel(args.model)
    model.allocate()

    cap = cv2.VideoCapture(video_source)
    if not cap.isOpened():
        print(f"Error: Could not open video source '{args.video}'")
        sys.exit(1)

    print("Running. Press 'q' to quit.")
    last_fire_time = 0.0

    while True:
        ret, frame = cap.read()
        if not ret:
            print("Failed to read frame, exiting.")
            break

        detections = model.detect(frame, nms=args.nms, tol=args.confidence)
        frame_h, frame_w = frame.shape[:2]
        frame_cx, frame_cy = frame_w // 2, frame_h // 2

        # Draw crosshair to visualize fire-priority center.
        cv2.drawMarker(
            frame,
            (frame_cx, frame_cy),
            (255, 255, 0),
            markerType=cv2.MARKER_CROSS,
            markerSize=24,
            thickness=2,
        )

        valid_detections = []
        for det in detections:
            fixed_bbox = sanitize_bbox(det["bbox"], frame_w, frame_h)
            if fixed_bbox is None:
                continue
            if not is_circle_like(
                frame,
                fixed_bbox,
                max_aspect_error=args.circle_max_aspect_error,
                min_circularity=args.circle_min_circularity,
                max_vertices=args.circle_max_vertices,
                min_fill_ratio=args.circle_min_fill_ratio,
                max_fill_ratio=args.circle_max_fill_ratio,
                min_enclosing_ratio=args.circle_min_enclosing_ratio,
            ):
                continue
            valid_detections.append(
                {
                    "id": det["id"],
                    "confidence": det["confidence"],
                    "bbox": fixed_bbox,
                }
            )

        cv2.putText(
            frame,
            f"raw={len(detections)} circles={len(valid_detections)} nms={args.nms}",
            (10, 24),
            cv2.FONT_HERSHEY_SIMPLEX,
            0.65,
            (0, 255, 255),
            2,
        )

        # Draw all bounding boxes
        for det in valid_detections:
            (x_min, y_min), (x_max, y_max) = det["bbox"]
            conf = det["confidence"]
            center_dist = center_distance_norm(det["bbox"], frame_w, frame_h)
            cv2.rectangle(frame, (x_min, y_min), (x_max, y_max), (0, 255, 0), 2)
            cv2.putText(
                frame,
                f"id={det['id']} {conf:.2f} d={center_dist:.2f}",
                (x_min, max(20, y_min - 8)),
                cv2.FONT_HERSHEY_SIMPLEX, 0.5, (0, 255, 0), 2,
            )

        # Fire on the highest-confidence detection when cooldown has elapsed
        now = time.time()
        if valid_detections and (now - last_fire_time) >= args.cooldown:
            best = max(
                valid_detections,
                key=lambda d: d["confidence"] - args.center_bias * center_distance_norm(d["bbox"], frame_w, frame_h),
            )
            (x_min, y_min), (x_max, y_max) = best["bbox"]
            best_center_dist = center_distance_norm(best["bbox"], frame_w, frame_h)

            if best_center_dist > args.max_center_distance:
                print(
                    f"Skipping fire: best target too far from center (d={best_center_dist:.2f}, limit={args.max_center_distance:.2f})"
                )
                cv2.putText(
                    frame,
                    "TARGET REJECTED (off-center)",
                    (10, 52),
                    cv2.FONT_HERSHEY_SIMPLEX,
                    0.65,
                    (0, 165, 255),
                    2,
                )
                cv2.imshow("Turret Automation", frame)
                if cv2.waitKey(1) & 0xFF == ord("q"):
                    break
                continue

            # Highlight the target that will be fired at
            cv2.rectangle(frame, (x_min, y_min), (x_max, y_max), (0, 0, 255), 3)
            cv2.putText(
                frame, "FIRING",
                (x_min, max(40, y_min - 28)),
                cv2.FONT_HERSHEY_SIMPLEX, 0.7, (0, 0, 255), 2,
            )

            if not dry_mode:
                print(f"Firing at bbox: ({x_min},{y_min}) -> ({x_max},{y_max})")
                spray.extinguish_fire(x_min, y_min, x_max, y_max)
            else:
                print(f"[dry-run] Would fire at bbox: ({x_min},{y_min}) -> ({x_max},{y_max})")

            last_fire_time = time.time()

        cv2.imshow("Turret Automation", frame)
        if cv2.waitKey(1) & 0xFF == ord("q"):
            break

    cap.release()
    cv2.destroyAllWindows()


if __name__ == "__main__":
    main()
