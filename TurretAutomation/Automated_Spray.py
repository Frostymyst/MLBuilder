from pymavlink import mavutil
import time
import math

master = None


def init_mavlink(connection_string='tcp:127.0.0.1:5760'):
    global master
    master = mavutil.mavlink_connection(connection_string, source_component=191, source_system=255)
    master.wait_heartbeat()
    print("Mavlink connected")

# GLOBAL VARIABLES ================================================================================================
# Sensor and Actuator Pins
WATER_PUMP_RELAY_NUMBER = 0      # Water pump control pin

# Gimbal angle limits (degrees)
GIMBAL_YAW_MIN_DEG = -90.0
GIMBAL_YAW_MAX_DEG = 90.0
GIMBAL_PITCH_MIN_DEG = -45.0
GIMBAL_PITCH_MAX_DEG = 45.0

# Manual Control Settings
MANUAL_STEP_DEG = 2.0      # Angle increment/decrement for WASD manual control

# Spray Pattern Settings
RING_STEP = 3             # Number of concentric rings to spray within the target
ANGLE_STEP = 12           # Number of spray points per ring (360/ANGLE_STEP = degrees between points)

# Timing Settings
SPRAY_DURATION = 2      # How long to spray at each point (seconds)
SERVO_SETTLE_TIME = 1   # Time to wait for servo to reach position (seconds)

# Camera Settings
CAMERA_FOV_HORIZONTAL = 60  # Camera horizontal field of view in degrees
CAMERA_FOV_VERTICAL = 45    # Camera vertical field of view in degrees
IMAGE_WIDTH = 640           # Image width in pixels
IMAGE_HEIGHT = 480          # Image height in pixels

STARTING_POS = {
    'x': 0.0,  # Yaw angle in degrees
    'y': 0.0,  # Pitch angle in degrees
}




# SETUP ===========================================================================================================



# READINGS ========================================================================================================
def get_lidar_distance():
    # TODO: Implement actual LiDAR reading for MAVLink
    return 1.0  # Mock distance in meters



# CONTROL SERVO FUNCTIONS =========================================================================================
def set_gimbal_angles(yaw_deg, pitch_deg):
    yaw_deg = max(GIMBAL_YAW_MIN_DEG, min(GIMBAL_YAW_MAX_DEG, float(yaw_deg)))
    pitch_deg = max(GIMBAL_PITCH_MIN_DEG, min(GIMBAL_PITCH_MAX_DEG, float(pitch_deg)))

    # MAV_CMD_DO_MOUNT_CONTROL — compatible with ArduPilot servo-based mounts (MNT_TYPE=1)
    # Requires ArduPilot mount parameters: MNT_TYPE=1 (Servo), MNT_RC_IN_TILT, MNT_RC_IN_PAN set
    master.mav.command_long_send(
        master.target_system,
        master.target_component,
        mavutil.mavlink.MAV_CMD_DO_MOUNT_CONTROL,
        0,
        pitch_deg,  # param1: pitch (deg, positive = up)
        0.0,        # param2: roll (deg, unused)
        yaw_deg,    # param3: yaw (deg, positive = clockwise)
        0.0,        # param4: empty
        0.0,        # param5: empty
        0.0,        # param6: empty
        2,          # param7: MAV_MOUNT_MODE_MAVLINK_TARGETING
    )
    time.sleep(SERVO_SETTLE_TIME)



def set_position(yaw_deg, pitch_deg):
    set_gimbal_angles(yaw_deg, pitch_deg)



def return_to_starting_pos():
    set_position(STARTING_POS['x'], STARTING_POS['y'])



# SPRAY FUNCTIONS AND CALCULATIONS ================================================================================
def spray_water(duration=SPRAY_DURATION):
    """Activate water pump relay for the specified duration, then turn it off."""
    # Turn relay ON
    master.mav.command_long_send(
        master.target_system,
        master.target_component,
        mavutil.mavlink.MAV_CMD_DO_SET_RELAY,
        0,
        WATER_PUMP_RELAY_NUMBER,  # param1: relay number
        1,                        # param2: 1 = ON
        0, 0, 0, 0, 0
    )
    time.sleep(duration)
    # Turn relay OFF
    master.mav.command_long_send(
        master.target_system,
        master.target_component,
        mavutil.mavlink.MAV_CMD_DO_SET_RELAY,
        0,
        WATER_PUMP_RELAY_NUMBER,  # param1: relay number
        0,                        # param2: 0 = OFF
        0, 0, 0, 0, 0
    )


def pixels_to_meters(pixel_x, pixel_y, lidar_distance):
    """
    Convert pixel coordinates to real-world meter offsets from camera center

    Args:
        pixel_x: X coordinate in pixels (0 = left edge)
        pixel_y: Y coordinate in pixels (0 = top edge)
        lidar_distance: Distance from LiDAR in meters

    Returns:
        (offset_x_meters, offset_y_meters): Real-world offsets from camera center
    """
    # Center the pixel coordinates (0,0 = image center)
    pixel_offset_x = pixel_x - (IMAGE_WIDTH / 2)
    pixel_offset_y = (IMAGE_HEIGHT / 2) - pixel_y  # Flip Y (pixels increase downward)

    # Convert pixel offset to angle
    angle_per_pixel_x = CAMERA_FOV_HORIZONTAL / IMAGE_WIDTH
    angle_per_pixel_y = CAMERA_FOV_VERTICAL / IMAGE_HEIGHT

    angle_x = pixel_offset_x * angle_per_pixel_x  # degrees
    angle_y = pixel_offset_y * angle_per_pixel_y  # degrees

    # Convert angle to meters using trigonometry
    # tan(angle) = opposite / adjacent
    offset_x_meters = lidar_distance * math.tan(math.radians(angle_x))
    offset_y_meters = lidar_distance * math.tan(math.radians(angle_y))

    return offset_x_meters, offset_y_meters


def calculate_target_info(top_left_x, top_left_y, bottom_right_x, bottom_right_y):
    """
    Calculate target center and radius from bounding box (in pixels)

    Args are in PIXELS from Connor's detection system
    """
    # Calculate center in pixels
    center_x_pixels = (top_left_x + bottom_right_x) / 2
    center_y_pixels = (top_left_y + bottom_right_y) / 2

    # Get current distance
    lidar_distance = get_lidar_distance()

    # Convert center from pixels to meters
    center_x_meters, center_y_meters = pixels_to_meters(
        center_x_pixels,
        center_y_pixels,
        lidar_distance
    )

    # Calculate radius in pixels
    width_pixels = abs(bottom_right_x - top_left_x)
    height_pixels = abs(bottom_right_y - top_left_y)
    radius_pixels = max(width_pixels, height_pixels) / 2

    # Convert radius to meters
    angle_per_pixel = CAMERA_FOV_HORIZONTAL / IMAGE_WIDTH  # degrees per pixel
    radius_angle = radius_pixels * angle_per_pixel  # degrees
    radius_meters = lidar_distance * math.tan(math.radians(radius_angle))

    TARGET_CENTRE = {'x': center_x_meters, 'y': center_y_meters}
    TARGET_RAD = radius_meters

    return TARGET_CENTRE, TARGET_RAD


def calculate_target_info_pixels(top_left_x, top_left_y, bottom_right_x, bottom_right_y):
    """Return target center/radius directly in image pixels for visualization."""
    center_x_pixels = (top_left_x + bottom_right_x) / 2
    center_y_pixels = (top_left_y + bottom_right_y) / 2

    width_pixels = abs(bottom_right_x - top_left_x)
    height_pixels = abs(bottom_right_y - top_left_y)
    radius_pixels = max(width_pixels, height_pixels) / 2

    return {"x": center_x_pixels, "y": center_y_pixels}, radius_pixels


def get_spray_points_pixels(top_left_x, top_left_y, bottom_right_x, bottom_right_y):
    """Build the ring spray pattern in image pixel coordinates for preview overlays."""
    target_centre, target_rad = calculate_target_info_pixels(
        top_left_x,
        top_left_y,
        bottom_right_x,
        bottom_right_y,
    )

    spray_points = [
        (int(round(target_centre["x"])), int(round(target_centre["y"])))
    ]

    for ring in range(1, RING_STEP + 1):
        ring_radius = (ring / RING_STEP) * target_rad

        for angle_index in range(ANGLE_STEP):
            angle = (angle_index / ANGLE_STEP) * 2 * math.pi
            point_x = target_centre["x"] + ring_radius * math.cos(angle)
            point_y = target_centre["y"] + ring_radius * math.sin(angle)
            spray_points.append((int(round(point_x)), int(round(point_y))))

    return spray_points

def meters_to_gimbal_angles(target_x, target_y, lidar_distance):
    if lidar_distance > 0:
        angle_x = math.atan2(target_x, lidar_distance) * (180 / math.pi)
        angle_y = math.atan2(target_y, lidar_distance) * (180 / math.pi)
    else:
        angle_x = 0
        angle_y = 0

    yaw_deg = STARTING_POS['x'] + angle_x
    pitch_deg = STARTING_POS['y'] + angle_y

    yaw_deg = max(GIMBAL_YAW_MIN_DEG, min(GIMBAL_YAW_MAX_DEG, yaw_deg))
    pitch_deg = max(GIMBAL_PITCH_MIN_DEG, min(GIMBAL_PITCH_MAX_DEG, pitch_deg))

    return yaw_deg, pitch_deg


def spray_target_in_rings(target_centre, target_rad, lidar_distance):
    # Aim at center
    center_yaw_deg, center_pitch_deg = meters_to_gimbal_angles(
        target_centre['x'],
        target_centre['y'],
        lidar_distance
    )
    set_position(center_yaw_deg, center_pitch_deg)

    # Spray center point
    spray_water()

    # Spray rings
    for ring in range(1, RING_STEP + 1):
        ring_radius = (ring / RING_STEP) * target_rad

        for angle_index in range(ANGLE_STEP):
            angle = (angle_index / ANGLE_STEP) * 2 * math.pi

            # Calculate position on ring
            point_x = target_centre['x'] + ring_radius * math.cos(angle)
            point_y = target_centre['y'] + ring_radius * math.sin(angle)

            # Convert to gimbal angles
            yaw_deg, pitch_deg = meters_to_gimbal_angles(point_x, point_y, lidar_distance)

            # Move to position
            set_position(yaw_deg, pitch_deg)

            # Spray
            spray_water()



# MAIN ============================================================================================================
def extinguish_fire(top_left_x, top_left_y, bottom_right_x, bottom_right_y):

    # Calculate target info
    TARGET_CENTRE, TARGET_RAD = calculate_target_info(
        top_left_x, top_left_y,
        bottom_right_x, bottom_right_y
    )

    # Get LiDAR distance
    LIDAR_DISTANCE = get_lidar_distance()

    # Execute spray pattern
    spray_target_in_rings(TARGET_CENTRE, TARGET_RAD, LIDAR_DISTANCE)

    # Return to starting position
    return_to_starting_pos()



if __name__ == "__main__":
    pass