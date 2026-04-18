from pymavlink import mavutil
import time
import math

master = None


def init_mavlink(connection_string='tcp:127.0.0.1:5760'):
    global master
    master = mavutil.mavlink_connection(connection_string, source_component=191, source_system=255)
    master.wait_heartbeat()
    print("Mavlink connected")

UINT16_MAX = (1 << 16) - 1

# GLOBAL VARIABLES ================================================================================================
# Servo Pin Assignments
SERVO_X_PIN = 13          # Servo controlling X-axis (Yaw)
SERVO_Y_PIN = 14          # Servo controlling Y-axis (Pitch)

SERVO_X_CHANNEL = 6
SERVO_Y_CHANNEL = 8

# Sensor and Actuator Pins
LIDAR_PIN = 1000000000            # LIDAR distance sensor pin                       (ASK FOR THE PIN TODAY)
WATER_PUMP_RELAY_NUMBER = 0      # Water pump control pin                           (ASK FOR THE PIN TODAY)

SERVO_LIMITS = {
    13: {
        'MIN_PWM': 900,
        'MAX_PWM': 2200,
        'NEUTRAL_PWM': 1550
    },
    14: {
        'MIN_PWM': 800,
        'MAX_PWM': 1400,
        'NEUTRAL_PWM': 1100
    }
}

# RC Channel limits (mirrors SERVO_LIMITS but keyed by channel number)
RC_CHANNEL_LIMITS = {
    SERVO_X_CHANNEL: {
        'MIN_PWM':     SERVO_LIMITS[SERVO_X_PIN]['MIN_PWM'],
        'MAX_PWM':     SERVO_LIMITS[SERVO_X_PIN]['MAX_PWM'],
        'NEUTRAL_PWM': SERVO_LIMITS[SERVO_X_PIN]['NEUTRAL_PWM'],
    },
    SERVO_Y_CHANNEL: {
        'MIN_PWM':     SERVO_LIMITS[SERVO_Y_PIN]['MIN_PWM'],
        'MAX_PWM':     SERVO_LIMITS[SERVO_Y_PIN]['MAX_PWM'],
        'NEUTRAL_PWM': SERVO_LIMITS[SERVO_Y_PIN]['NEUTRAL_PWM'],
    },
}

# Servo 13 PWM Limits
SERVO_Y_MIN_PWM = 800      # Minimum PWM value for servos                            (TEST AND FIND TODAY)
SERVO_Y_MAX_PWM = 2500      # Maximum PWM value for servos                            (TEST AND FIND TODAY)
SERVO_Y_NEUTRAL_PWM = 1650  # Neutral/center PWM value for servos                     (TEST AND FIND TODAY)

# Servo PWM Limits
SERVO_X_MIN_PWM = 900      # Minimum PWM value for servos                            (TEST AND FIND TODAY)
SERVO_X_MAX_PWM = 1600      # Maximum PWM value for servos                            (TEST AND FIND TODAY)
SERVO_X_NEUTRAL_PWM = 1280  # Neutral/center PWM value for servos                     (TEST AND FIND TODAY)

# Manual Control Settings
MANUAL_STEP = 100          # PWM increment/decrement for WASD manual control

# Spray Pattern Settings
RING_STEP = 3             # Number of concentric rings to spray within the target
ANGLE_STEP = 12           # Number of spray points per ring (360/ANGLE_STEP = degrees between points)

# Timing Settings
SPRAY_DURATION = 2      # How long to spray at each point (seconds)
SERVO_SETTLE_TIME = 1   # Time to wait for servo to reach position (seconds)

# ===== ADD THESE NEW VARIABLES =====
# Camera Settings
CAMERA_FOV_HORIZONTAL = 60  # Camera horizontal field of view in degrees (CHECK YOUR CAMERA SPECS)
CAMERA_FOV_VERTICAL = 45    # Camera vertical field of view in degrees   (CHECK YOUR CAMERA SPECS)
IMAGE_WIDTH = 640           # Image width in pixels from Connor's camera
IMAGE_HEIGHT = 480          # Image height in pixels from Connor's camera

STARTING_POS = {
    'x': RC_CHANNEL_LIMITS[SERVO_X_CHANNEL]['NEUTRAL_PWM'], # X servo PWM position
    'y': RC_CHANNEL_LIMITS[SERVO_Y_CHANNEL]['NEUTRAL_PWM']  # Y servo PWM position
}




# SETUP ===========================================================================================================
def manual_control():
    """Use WASD to manually position servos and set STARTING_POS"""
    global STARTING_POS

    current_x = STARTING_POS['x']
    current_y = STARTING_POS['y']

    print("\n=== Manual Servo Control ===")
    print("W = Up, S = Down, A = Left, D = Right")
    print("Press ENTER to confirm STARTING_POS")
    print("Current position will be displayed after each movement\n")

    set_position(current_x, current_y)

    while True:
        print(f"Current: X={current_x}, Y={current_y}")
        key = input("Enter command (w/a/s/d) or press ENTER to confirm: ").lower().strip()

        if key == '':
            STARTING_POS['x'] = current_x
            STARTING_POS['y'] = current_y
            print(f"\nSTARTING_POS set to: X={current_x}, Y={current_y}\n")
            break
        elif key == 'w':  # Up
            # current_y = min(SERVO_LIMITS[SERVO_Y_PIN]['MAX_PWM'], current_y + MANUAL_STEP)
            current_y += MANUAL_STEP
            set_rc_channel(SERVO_Y_CHANNEL, current_y)
        elif key == 's':  # Down
            # current_y = max(SERVO_LIMITS[SERVO_Y_PIN]['MIN_PWM'], current_y - MANUAL_STEP)
            current_y -= MANUAL_STEP
            set_rc_channel(SERVO_Y_CHANNEL, current_y)
        elif key == 'a':  # Left
            current_x = max(SERVO_LIMITS[SERVO_X_PIN]['MIN_PWM'], current_x - MANUAL_STEP)
            set_rc_channel(SERVO_X_CHANNEL, current_x)
        elif key == 'd':  # Right
            current_x = min(SERVO_LIMITS[SERVO_X_PIN]['MAX_PWM'], current_x + MANUAL_STEP)
            set_rc_channel(SERVO_X_CHANNEL, current_x)
        else:
            print("Invalid input. Use w/a/s/d or ENTER")



# READINGS ========================================================================================================
def get_lidar_distance():
    # TODO: Implement actual LiDAR reading for MAVLink
    return 1.0  # Mock distance in meters



# CONTROL SERVO FUNCTIONS =========================================================================================
def set_servo(servo_pin, pwm_value):
    pwm_value = max(SERVO_LIMITS[servo_pin]['MIN_PWM'], min(SERVO_LIMITS[servo_pin]['MAX_PWM'], pwm_value))
    master.mav.command_long_send(
        master.target_system,
        master.target_component,
        mavutil.mavlink.MAV_CMD_DO_SET_SERVO,
        0,
        servo_pin,      # param1: Servo instance number
        pwm_value,      # param2: PWM value
        0, 0, 0, 0, 0
    )

def set_rc_channel(rc_channel, pwm_value):
    if rc_channel in RC_CHANNEL_LIMITS:
        pwm_value = max(RC_CHANNEL_LIMITS[rc_channel]['MIN_PWM'],
                        min(RC_CHANNEL_LIMITS[rc_channel]['MAX_PWM'], pwm_value))
        
    channels = [UINT16_MAX]*8 + [UINT16_MAX] * 10
    channels[rc_channel - 1] = pwm_value
    print(channels)
    master.mav.rc_channels_override_send(
        master.target_system,
        master.target_component,
        *channels
    )
    time.sleep(SERVO_SETTLE_TIME)



def set_position(x_pwm, y_pwm):
    set_rc_channel(SERVO_X_CHANNEL, x_pwm)
    set_rc_channel(SERVO_Y_CHANNEL, y_pwm)



def return_to_starting_pos():
    set_position(STARTING_POS['x'], STARTING_POS['y'])



# SPRAY FUNCTIONS AND CALCULATIONS ================================================================================
def spray_water(duration=SPRAY_DURATION):
    # Turn on pump
    master.mav.command_long_send(
        master.target_system,
        master.target_component,
        mavutil.mavlink.MAV_CMD_DO_REPEAT_RELAY,
        0,
        WATER_PUMP_RELAY_NUMBER,
        1,
        SPRAY_DURATION,
        0, 0, 0, 0
    )
#     time.sleep(duration)
#
#     # Turn off pump
#     master.mav.command_long_send(
#         master.target_system,
#         master.target_component,
#         mavutil.mavlink.MAV_CMD_DO_SET_RELAY,
#         0,
#         WATER_PUMP_RELAY_NUMBER,
#         0,
#         0, 0, 0, 0, 0
#     )


# UPDATE TODAY WITH TESTS!
# Convert pixels to meters based on camera FOV and LiDAR distance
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



# UPDATE TODAY WITH TESTS!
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

''' Depreciated
# UPDATE TODAY WITH TESTS!
def meters_to_servo_pwm(target_x, target_y, lidar_distance):
    # Calculate angles needed to point at target
    if lidar_distance > 0:
        angle_x = math.atan2(target_x, lidar_distance) * (180 / math.pi)
        angle_y = math.atan2(target_y, lidar_distance) * (180 / math.pi)
    else:
        angle_x = 0
        angle_y = 0

    # Convert angles to PWM (assuming ±45 degrees maps to PWM range)
    pwm_per_degree = (SERVO_MAX_PWM - SERVO_MIN_PWM) / 90  # 90 degrees total range

    x_pwm = STARTING_POS['x'] + int(angle_x * pwm_per_degree)
    y_pwm = STARTING_POS['y'] + int(angle_y * pwm_per_degree)

    # Clamp to servo limits
    x_pwm = max(SERVO_MIN_PWM, min(SERVO_MAX_PWM, x_pwm))
    y_pwm = max(SERVO_MIN_PWM, min(SERVO_MAX_PWM, y_pwm))

    return x_pwm, y_pwm
'''

def meters_to_rc_pwm(target_x, target_y, lidar_distance):
    if lidar_distance > 0:
        angle_x = math.atan2(target_x, lidar_distance) * (180 / math.pi)
        angle_y = math.atan2(target_y, lidar_distance) * (180 / math.pi)
    else:
        angle_x = 0
        angle_y = 0

    x_limits = RC_CHANNEL_LIMITS[SERVO_X_CHANNEL]
    y_limits = RC_CHANNEL_LIMITS[SERVO_Y_CHANNEL]

    x_pwm_per_degree = (x_limits['MAX_PWM'] - x_limits['MIN_PWM']) / 90
    y_pwm_per_degree = (y_limits['MAX_PWM'] - y_limits['MIN_PWM']) / 90

    x_pwm = STARTING_POS['x'] + int(angle_x * x_pwm_per_degree)
    y_pwm = STARTING_POS['y'] + int(angle_y * y_pwm_per_degree)

    x_pwm = max(x_limits['MIN_PWM'], min(x_limits['MAX_PWM'], x_pwm))
    y_pwm = max(y_limits['MIN_PWM'], min(y_limits['MAX_PWM'], y_pwm))

    return x_pwm, y_pwm


def spray_target_in_rings(target_centre, target_rad, lidar_distance):
    # Aim at center
    center_x_pwm, center_y_pwm = meters_to_rc_pwm(
        target_centre['x'],
        target_centre['y'],
        lidar_distance
    )
    set_position(center_x_pwm, center_y_pwm)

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

            # Convert to servo PWM
            x_pwm, y_pwm = meters_to_rc_pwm(point_x, point_y, lidar_distance)

            # Move to position
            set_position(x_pwm, y_pwm)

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
    # print("Step 1: Set starting position aka centre the camera")
    # manual_control()

    # print("Enter the appropriate values. Connor's Bounding Box Data (in PIXELS).")
    # Demo - these are now PIXEL values from Connor's detection
    # extinguish_fire(
    #     top_left_x=100,      # pixels
    #     top_left_y=50,       # pixels
    #     bottom_right_x=300,  # pixels
    #     bottom_right_y=250   # pixels
    # )


    # set_servo(SERVO_X_PIN, SERVO_LIMITS[SERVO_X_PIN]["MIN_PWM"])
    # time.sleep(1)
    # set_servo(SERVO_X_PIN, SERVO_LIMITS[SERVO_X_PIN]["MAX_PWM"])
    # time.sleep(1)
    # set_servo(SERVO_X_PIN, SERVO_LIMITS[SERVO_X_PIN]["NEUTRAL_PWM"])
    # time.sleep(1)
    # set_servo(SERVO_Y_PIN, SERVO_LIMITS[SERVO_Y_PIN]["MIN_PWM"])
    # time.sleep(1)
    # set_servo(SERVO_Y_PIN, SERVO_LIMITS[SERVO_Y_PIN]["MAX_PWM"])
    # time.sleep(1)
    # set_servo(SERVO_Y_PIN, SERVO_LIMITS[SERVO_Y_PIN]["NEUTRAL_PWM"])

    # set_servo(14, 800)
    # time.sleep(1)
    # set_servo(14, 1400)
    # time.sleep(1)
    # set_servo(14, 1100)
    # spray_water()
    

    #WORKING METHOD
    #set_rc_channel(SERVO_Y_CHANNEL, 2000)
    #time.sleep(1)
    #set_rc_channel(SERVO_Y_CHANNEL, 1000)


    print("\n=== Manual PWM Test ===")
    print("Enter X and Y PWM values to move servos directly.")
    print("Press ENTER with no input to exit.\n")

    while True:
        raw = input("Enter X Y (e.g. 1500 1100): ").strip()

        if raw == '':
            print("Exiting.")
            break

        try:
            x_pwm, y_pwm = map(int, raw.split())
            print(f"Moving to X={x_pwm}, Y={y_pwm}")
            set_position(x_pwm, y_pwm)
        except ValueError:
            print("Invalid input. Enter two integers separated by a space (e.g. 1500 1100)")