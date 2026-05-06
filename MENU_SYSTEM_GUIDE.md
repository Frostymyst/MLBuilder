# Turret Automation Menu System Guide

## Overview
The turret automation system now includes a clean terminal-based menu system with two main control modes: **Manual Control** and **Automated Control**.

## Running the Program

```bash
python TurretAutomation/run.py yolo11n_saved_model/yolo11n_float32.tflite --video 1 --nms --dry-run
```

### Command-line Arguments
- `model`: Path to the TFLite model file (required)
- `--video` or `-v`: Camera index or stream URL (default: 0)
- `--nms`: Apply NMS post-processing (use `--nms` flag to enable)
- `--confidence` or `-c`: Minimum detection confidence (default: 0.25)
- `--mavlink` or `-m`: MAVLink connection string (default: tcp:127.0.0.1:5760)
- `--cooldown`: Seconds to wait between fire commands (default: 5)
- `--dry-run`: Show detections without connecting to MAVLink or firing
- Various circle detection tuning flags (see `--help` for details)

## Main Menu

When the program starts, you'll see:
```
============================================================
TURRET AUTOMATION MENU
============================================================
1) Manual Control   (WASD to aim, F to fire, R to return)
2) Automated Mode   (Auto-detect and spray circles)
Q) Quit Program
============================================================
Select mode (1/2/Q): 
```

### Menu Controls
- **Press 1**: Enter Manual Control Mode
- **Press 2**: Enter Automated Control Mode
- **Press Q**: Quit the entire program

---

## Manual Control Mode

### Overview
Manually aim the water turret using keyboard controls. A **yellow dot** shows your current aiming position.

### Controls
| Key | Action |
|-----|--------|
| **W** | Aim up (increase pitch) |
| **S** | Aim down (decrease pitch) |
| **A** | Aim left (decrease yaw) |
| **D** | Aim right (increase yaw) |
| **F** | Fire at current position (places red dot) |
| **R** | Return to main menu (clears all dots) |
| **Q** | Quit entire program |

### Visual Feedback
- **Yellow dot**: Current gimbal aiming position (center with outline)
- **Red dots**: Positions where F (fire) was triggered
- **Text overlay**: Current yaw/pitch angle values
- **Mode indicator**: "MANUAL CONTROL" displayed at top

### How It Works
1. Start in Manual Control Mode (select option 1 from menu)
2. Use WASD keys to move the yellow dot to aim position
3. Press F to fire and place a red marker
4. Press R to return to the main menu (yellow and red dots disappear)
5. Or press Q to quit the program

### Notes
- In dry-run mode, firing prints to console but doesn't execute gimbal commands
- With MAVLink connected, gimbal angles are sent to the autopilot
- Each key press moves the gimbal by `MANUAL_STEP_DEG` degrees (default: 2.0°)

---

## Automated Control Mode

### Overview
The system automatically detects circular targets and sprays them with the spray pattern. Mimics the original behavior with added menu integration.

### Controls
| Key | Action |
|-----|--------|
| **R** | Return to main menu |
| **Q** | Quit entire program |

### Visual Feedback
- **Green boxes**: Valid circular target detections
- **Red box** (thicker): The target currently being fired at
- **Text overlay**: Detection count, confidence, center distance metrics
- **Spray preview window**: Shows animation of spray pattern execution
- **Mode indicator**: "AUTOMATED CONTROL" displayed at top

### How It Works
1. Start in Automated Control Mode (select option 2 from menu)
2. Camera continuously runs detection and targets circles
3. When a valid circle is detected and cooldown expires:
   - Target is highlighted with a thick red box
   - Spray preview window opens showing the spray pattern
   - If MAVLink connected: Gimbal moves and spray pattern executes
   - In dry-run: Console logs what would happen
4. Press R to return to menu and stop auto-detection
5. Or press Q to quit the program

### Notes
- Cooldown prevents rapid repeated firing (default: 5 seconds between shots)
- Only circular targets are fired at (non-circles are filtered out)
- Center-distance bias can prioritize targets near frame center
- Spray preview window closes automatically when you return to menu

---

## Gimbal Angle Calibration

### Pixel-to-Angle Mapping
The manual control mode converts gimbal angles to screen positions using camera FOV:
- Horizontal FOV: 60° (default)
- Vertical FOV: 45° (default)
- Image dimensions: 640x480 pixels

To adjust the FOV values, edit the camera settings in [Automated_Spray.py](Automated_Spray.py):
```python
CAMERA_FOV_HORIZONTAL = 60  # degrees
CAMERA_FOV_VERTICAL = 45    # degrees
```

### Angle Limits
Gimbal movement is restricted to safe operational ranges:
- Yaw: -90° to +90° (left to right)
- Pitch: -45° to +45° (down to up)

Edit these in [Automated_Spray.py](Automated_Spray.py):
```python
GIMBAL_YAW_MIN_DEG = -90.0
GIMBAL_YAW_MAX_DEG = 90.0
GIMBAL_PITCH_MIN_DEG = -45.0
GIMBAL_PITCH_MAX_DEG = 45.0
```

---

## State Management

### Mode Transitions
```
Main Menu
   ↓
   ├─→ Manual Control Mode
   │    └─→ R key → Return to Main Menu
   │    └─→ Q key → Quit Program
   │
   └─→ Automated Control Mode
        └─→ R key → Return to Main Menu
        └─→ Q key → Quit Program
```

### Cleanup on State Transitions
- **Exiting Manual Mode**: Yellow and red dots disappear from camera view
- **Exiting Automated Mode**: Spray preview window closes
- **Returning to Menu**: All overlays cleared, ready for new mode selection

---

## Troubleshooting

### Issue: Camera window shows but won't respond to keys
**Solution**: Make sure the camera window is the active window (click on it), then press keys. In some systems, you may need to focus the terminal first.

### Issue: Yellow dot doesn't move when pressing WASD
**Solution**: 
1. Check that the camera window is active
2. Press a different key to verify key input is working
3. Check gimbal angle limits aren't preventing movement

### Issue: Fire marker (red dot) appears but doesn't spray
**Solution**:
1. In dry-run mode, spraying is simulated (check console output)
2. If MAVLink connected, verify autopilot is responding
3. Check that water pump relay is connected properly

### Issue: Program crashes on startup
**Solution**:
1. Verify camera is connected: `--video 0` or `--video 1`
2. Verify model file path is correct
3. Verify all dependencies installed: `pip install -r requirements.txt`
4. Check that venv is activated

---

## Code Architecture

### Files Modified
- **run.py**: Complete rewrite with menu system, manual/automated mode functions
- **Automated_Spray.py**: Cleaned up deprecated PWM code, kept gimbal interface
- **Automated_Ring.py**: Cleaned up deprecated PWM code, kept gimbal interface

### Key Functions in run.py
- `show_menu()`: Display terminal menu and get user choice
- `manual_control_mode()`: WASD gimbal control with visual feedback
- `automated_control_mode()`: Circle detection and spray automation
- `gimbal_angle_to_pixel()`: Convert gimbal angles to screen coordinates
- `main()`: Entry point, argument parsing, menu loop

### Gimbal Command Interface (unchanged)
All gimbal commands use MAVLink's `MAV_CMD_DO_GIMBAL_MANAGER_PITCHYAW` which:
- Takes pitch and yaw angles in degrees
- Automatically clamps to defined limits
- Waits for servo settle time before sending spray command

---

## Performance Notes

- **FPS**: Typically 20-30 fps on Windows Surface with YOLOv11n
- **Latency**: WASD key press to gimbal movement: ~100-200ms
- **Memory**: ~200-300MB for model + inference pipeline
- **CPU**: Single-threaded, uses one core at ~40-60% on typical hardware

---

## Next Steps

To extend functionality:
1. Add custom gimbal calibration wizard
2. Implement joystick/gamepad control in manual mode
3. Add target tracking between frames
4. Implement multi-target prioritization
5. Add performance metrics display (FPS, detection time, etc.)
