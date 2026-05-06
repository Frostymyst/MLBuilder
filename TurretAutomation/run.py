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
from datetime import datetime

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

PREVIEW_DIR = ROOT / "TurretAutomation" / "captures"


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


def render_preview_canvas(preview_base, bbox, spray_points, completed_points, elapsed_seconds, active_point=None, active_step_text=""):
    canvas = preview_base.copy()
    (x_min, y_min), (x_max, y_max) = bbox

    cv2.rectangle(canvas, (x_min, y_min), (x_max, y_max), (0, 255, 0), 2)

    for start, end in zip(completed_points, completed_points[1:]):
        cv2.line(canvas, start, end, (255, 0, 255), 2)

    for point_x, point_y in completed_points:
        cv2.circle(canvas, (point_x, point_y), 5, (0, 0, 255), -1)

    if active_point is not None:
        if completed_points:
            cv2.line(canvas, completed_points[-1], active_point, (255, 255, 0), 2)
        cv2.circle(canvas, active_point, 7, (0, 255, 255), -1)

    cv2.putText(
        canvas,
        f"spray_points={len(spray_points)} elapsed={elapsed_seconds:.1f}s",
        (10, max(30, y_min - 12)),
        cv2.FONT_HERSHEY_SIMPLEX,
        0.7,
        (0, 0, 255),
        2,
    )
    cv2.putText(
        canvas,
        f"move={spray.SERVO_SETTLE_TIME:.1f}s spray={spray.SPRAY_DURATION:.1f}s {active_step_text}",
        (10, max(58, y_min + 24)),
        cv2.FONT_HERSHEY_SIMPLEX,
        0.65,
        (255, 255, 0),
        2,
    )
    return canvas


def start_spray_preview(frame, bbox):
    preview = frame.copy()
    (x_min, y_min), (x_max, y_max) = bbox

    spray_points = spray.get_spray_points_pixels(x_min, y_min, x_max, y_max)
    PREVIEW_DIR.mkdir(parents=True, exist_ok=True)
    timestamp = datetime.now().strftime("%Y%m%d_%H%M%S_%f")
    preview_path = PREVIEW_DIR / f"spray_preview_{timestamp}.png"

    preview_state = {
        "preview_base": preview,
        "bbox": bbox,
        "spray_points": spray_points,
        "completed_points": [],
        "current_index": 0,
        "phase": "move",
        "phase_started_at": time.time(),
        "elapsed_seconds": 0.0,
        "preview_path": preview_path,
        "final_saved": False,
        "last_canvas": render_preview_canvas(preview, bbox, spray_points, [], 0.0),
    }
    cv2.imshow("Spray Preview", preview_state["last_canvas"])
    return preview_state


def advance_spray_preview(preview_state):
    if preview_state is None:
        return None

    spray_points = preview_state["spray_points"]
    current_index = preview_state["current_index"]

    if current_index >= len(spray_points):
        if not preview_state["final_saved"]:
            cv2.imwrite(str(preview_state["preview_path"]), preview_state["last_canvas"])
            preview_state["final_saved"] = True
        cv2.imshow("Spray Preview", preview_state["last_canvas"])
        return preview_state

    point = spray_points[current_index]
    step_number = current_index + 1
    step_total = len(spray_points)
    now = time.time()

    if preview_state["phase"] == "move":
        preview_state["last_canvas"] = render_preview_canvas(
            preview_state["preview_base"],
            preview_state["bbox"],
            spray_points,
            preview_state["completed_points"],
            preview_state["elapsed_seconds"],
            active_point=point,
            active_step_text=f"moving_to={step_number}/{step_total}",
        )
        cv2.imshow("Spray Preview", preview_state["last_canvas"])

        if now - preview_state["phase_started_at"] >= spray.SERVO_SETTLE_TIME:
            preview_state["elapsed_seconds"] += spray.SERVO_SETTLE_TIME
            preview_state["completed_points"].append(point)
            preview_state["phase"] = "spray"
            preview_state["phase_started_at"] = now

    else:
        preview_state["last_canvas"] = render_preview_canvas(
            preview_state["preview_base"],
            preview_state["bbox"],
            spray_points,
            preview_state["completed_points"],
            preview_state["elapsed_seconds"],
            active_step_text=f"spraying={step_number}/{step_total}",
        )
        cv2.imshow("Spray Preview", preview_state["last_canvas"])

        if now - preview_state["phase_started_at"] >= spray.SPRAY_DURATION:
            preview_state["elapsed_seconds"] += spray.SPRAY_DURATION
            preview_state["current_index"] += 1
            preview_state["phase"] = "move"
            preview_state["phase_started_at"] = now

            if preview_state["current_index"] >= len(spray_points) and not preview_state["final_saved"]:
                cv2.imwrite(str(preview_state["preview_path"]), preview_state["last_canvas"])
                preview_state["final_saved"] = True

    return preview_state


def gimbal_angle_to_pixel(yaw_deg, pitch_deg, frame_w, frame_h, camera_fov_h=60, camera_fov_v=45):
    """
    Convert gimbal angles to approximate pixel position on camera frame.
    Assumes gimbal is centered at frame center and calibrated angles map to field of view.
    """
    # Normalize angles to pixel space (assuming starting pos is 0,0 = frame center)
    pixels_per_deg_x = frame_w / camera_fov_h
    pixels_per_deg_y = frame_h / camera_fov_v
    
    pixel_x = int((frame_w / 2) + (yaw_deg * pixels_per_deg_x))
    pixel_y = int((frame_h / 2) - (pitch_deg * pixels_per_deg_y))  # Flip Y axis
    
    # Clamp to frame bounds
    pixel_x = max(0, min(frame_w - 1, pixel_x))
    pixel_y = max(0, min(frame_h - 1, pixel_y))
    
    return pixel_x, pixel_y


def manual_control_mode(cap, frame_w, frame_h, dry_mode):
    """
    Manual gimbal control mode with WASD keys.
    WASD: Move gimbal (yellow dot)
    F: Fire (red dot marker)
    R: Return to menu
    Q: Quit
    """
    current_yaw = spray.STARTING_POS['x']
    current_pitch = spray.STARTING_POS['y']
    fire_markers = []  # List of (x, y) positions where fire was triggered
    
    print("\n" + "="*60)
    print("MANUAL CONTROL MODE")
    print("="*60)
    print("W/A/S/D - Move gimbal")
    print("F - Fire")
    print("R - Return to menu")
    print("Q - Quit")
    print("="*60 + "\n")
    
    while True:
        ret, frame = cap.read()
        if not ret:
            print("Failed to read frame, exiting manual mode.")
            break
        
        frame_h, frame_w = frame.shape[:2]
        
        # Draw mode indicator
        cv2.putText(
            frame,
            "MANUAL CONTROL",
            (10, 30),
            cv2.FONT_HERSHEY_SIMPLEX,
            0.8,
            (0, 255, 255),
            2,
        )
        
        # Draw gimbal info
        cv2.putText(
            frame,
            f"Gimbal: yaw={current_yaw:.1f}° pitch={current_pitch:.1f}°",
            (10, 60),
            cv2.FONT_HERSHEY_SIMPLEX,
            0.6,
            (0, 255, 255),
            2,
        )
        
        # Draw current aim position (yellow dot)
        aim_x, aim_y = gimbal_angle_to_pixel(current_yaw, current_pitch, frame_w, frame_h)
        cv2.circle(frame, (aim_x, aim_y), 10, (0, 255, 255), -1)  # Yellow dot
        cv2.circle(frame, (aim_x, aim_y), 12, (0, 255, 255), 2)   # Yellow outline
        
        # Draw fire markers (red dots)
        for fx, fy in fire_markers:
            cv2.circle(frame, (fx, fy), 6, (0, 0, 255), -1)
        
        # Draw controls help text
        help_text = "W=Up S=Down A=Left D=Right | F=Fire R=Menu Q=Quit"
        cv2.putText(
            frame,
            help_text,
            (10, frame_h - 10),
            cv2.FONT_HERSHEY_SIMPLEX,
            0.5,
            (200, 200, 200),
            1,
        )
        
        cv2.imshow("Turret Automation - Manual Control", frame)
        
        key = cv2.waitKey(30) & 0xFF
        
        if key == ord('q'):  # Quit
            return "quit"
        elif key == ord('r'):  # Return to menu
            cv2.destroyWindow("Turret Automation - Manual Control")
            print("Returning to menu...\n")
            return "menu"
        elif key == ord('w'):  # Up (increase pitch)
            current_pitch = min(current_pitch + spray.MANUAL_STEP_DEG, spray.GIMBAL_PITCH_MAX_DEG)
            print(f"  Pitch: {current_pitch:.1f}°")
        elif key == ord('s'):  # Down (decrease pitch)
            current_pitch = max(current_pitch - spray.MANUAL_STEP_DEG, spray.GIMBAL_PITCH_MIN_DEG)
            print(f"  Pitch: {current_pitch:.1f}°")
        elif key == ord('a'):  # Left (decrease yaw)
            current_yaw = max(current_yaw - spray.MANUAL_STEP_DEG, spray.GIMBAL_YAW_MIN_DEG)
            print(f"  Yaw: {current_yaw:.1f}°")
        elif key == ord('d'):  # Right (increase yaw)
            current_yaw = min(current_yaw + spray.MANUAL_STEP_DEG, spray.GIMBAL_YAW_MAX_DEG)
            print(f"  Yaw: {current_yaw:.1f}°")
        elif key == ord('f'):  # Fire
            fire_x, fire_y = gimbal_angle_to_pixel(current_yaw, current_pitch, frame_w, frame_h)
            fire_markers.append((fire_x, fire_y))
            print(f"  FIRE at yaw={current_yaw:.1f}° pitch={current_pitch:.1f}°")
            if not dry_mode:
                try:
                    spray.set_gimbal_angles(current_yaw, current_pitch)
                    spray.spray_water()
                except Exception as e:
                    print(f"  Error firing: {e}")


def automated_control_mode(cap, model, args, dry_mode):
    """
    Automated fire mode - detects circles and sprays on command.
    R: Return to menu
    Q: Quit
    """
    print("\n" + "="*60)
    print("AUTOMATED CONTROL MODE")
    print("="*60)
    print("R - Return to menu")
    print("Q - Quit")
    print("="*60 + "\n")
    
    last_fire_time = 0.0
    preview_state = None
    
    while True:
        ret, frame = cap.read()
        if not ret:
            print("Failed to read frame, exiting automated mode.")
            break
        
        detections = model.detect(frame, nms=args.nms, tol=args.confidence)
        frame_h, frame_w = frame.shape[:2]
        frame_cx, frame_cy = frame_w // 2, frame_h // 2
        preview_state = advance_spray_preview(preview_state)
        
        # Draw mode indicator
        cv2.putText(
            frame,
            "AUTOMATED CONTROL",
            (10, 30),
            cv2.FONT_HERSHEY_SIMPLEX,
            0.8,
            (0, 255, 0),
            2,
        )
        
        # Draw crosshair to visualize fire-priority center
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
            (10, 60),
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
                    (10, 90),
                    cv2.FONT_HERSHEY_SIMPLEX,
                    0.65,
                    (0, 165, 255),
                    2,
                )
                cv2.imshow("Turret Automation - Automated Control", frame)
                key = cv2.waitKey(1) & 0xFF
                if key == ord('q'):
                    return "quit"
                elif key == ord('r'):
                    cv2.destroyWindow("Turret Automation - Automated Control")
                    print("Returning to menu...\n")
                    return "menu"
                continue
            
            # Highlight the target that will be fired at
            cv2.rectangle(frame, (x_min, y_min), (x_max, y_max), (0, 0, 255), 3)
            cv2.putText(
                frame, "FIRING",
                (x_min, max(40, y_min - 28)),
                cv2.FONT_HERSHEY_SIMPLEX, 0.7, (0, 0, 255), 2,
            )
            
            if preview_state is None or preview_state.get("final_saved", False):
                preview_state = start_spray_preview(frame, best["bbox"])
            
            preview_path = preview_state["preview_path"]
            spray_count = len(preview_state["spray_points"])
            preview_duration = len(preview_state["spray_points"]) * (
                spray.SERVO_SETTLE_TIME + spray.SPRAY_DURATION
            )
            
            if not dry_mode:
                print(f"Firing at bbox: ({x_min},{y_min}) -> ({x_max},{y_max})")
                print(f"Spray preview saved to: {preview_path} ({preview_duration:.1f}s animation)")
                try:
                    spray.extinguish_fire(x_min, y_min, x_max, y_max)
                except Exception as e:
                    print(f"Error firing: {e}")
            else:
                print(f"[dry-run] Would fire at bbox: ({x_min},{y_min}) -> ({x_max},{y_max})")
                print(
                    f"[dry-run] Spray preview saved to: {preview_path} "
                    f"({spray_count} red dots, {preview_duration:.1f}s animation)"
                )
            
            last_fire_time = time.time()
        
        cv2.imshow("Turret Automation - Automated Control", frame)
        key = cv2.waitKey(1) & 0xFF
        
        if key == ord('q'):  # Quit
            return "quit"
        elif key == ord('r'):  # Return to menu
            cv2.destroyWindow("Turret Automation - Automated Control")
            print("Returning to menu...\n")
            return "menu"


def show_menu():
    """Display the main menu in terminal and return user's choice."""
    print("\n" + "="*60)
    print("TURRET AUTOMATION MENU")
    print("="*60)
    print("1) Manual Control   (WASD to aim, F to fire, R to return)")
    print("2) Automated Mode   (Auto-detect and spray circles)")
    print("Q) Quit Program")
    print("="*60)
    choice = input("Select mode (1/2/Q): ").strip().upper()
    return choice


def main():
    parser = argparse.ArgumentParser(
        prog="turret_run",
        description="Live inference + turret fire control with menu system"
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

    # Connect to MAVLink unless in dry mode
    if not dry_mode:
        print(f"Connecting to MAVLink at {args.mavlink} ...")
        try:
            spray.init_mavlink(args.mavlink)
        except Exception as e:
            print(f"Warning: MAVLink connection failed: {e}")
            print("Continuing in dry-run mode...")
            dry_mode = True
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

    print("Model and camera loaded successfully.\n")
    PREVIEW_DIR.mkdir(parents=True, exist_ok=True)
    
    # Get frame dimensions
    ret, test_frame = cap.read()
    if ret:
        frame_h, frame_w = test_frame.shape[:2]
    else:
        frame_w, frame_h = 640, 480

    # Main menu loop
    while True:
        choice = show_menu()
        
        if choice == "1":
            result = manual_control_mode(cap, frame_w, frame_h, dry_mode)
            if result == "quit":
                break
        elif choice == "2":
            result = automated_control_mode(cap, model, args, dry_mode)
            if result == "quit":
                break
        elif choice == "Q":
            break
        else:
            print("Invalid choice. Please select 1, 2, or Q.")

    cap.release()
    cv2.destroyAllWindows()
    print("\nProgram terminated.")


if __name__ == "__main__":
    main()
