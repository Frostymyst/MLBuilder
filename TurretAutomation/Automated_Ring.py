from pymavlink import mavutil
import time
import math

master = mavutil.mavlink_connection('tcp:127.0.0.1:5760', source_component=191, source_system=255)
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
WATER_PUMP_RELAY_NUMBER = 0       # Water pump control pin                           (ASK FOR THE PIN TODAY)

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

# Manual Control Settings
MANUAL_STEP = 100          # PWM increment/decrement for WASD manual control

# Spray Pattern Settings
RING_STEP = 3              # Number of concentric rings to spray within the target
ANGLE_STEP = 12            # Number of spray points per ring (360/ANGLE_STEP = degrees between points)

# Timing Settings
SPRAY_DURATION = 2         # How long to spray at each point (seconds)
SERVO_SETTLE_TIME = 1      # Time to wait for servo to reach position (seconds)

# Spray Size Settings
TARGET_DIAMETER_M = 0.02   # Required spray diameter in meters (2cm competition requirement)
TARGET_RADIUS_M = TARGET_DIAMETER_M / 2

STARTING_POS = {
    'x': RC_CHANNEL_LIMITS[SERVO_X_CHANNEL]['NEUTRAL_PWM'],  # X servo PWM position
    'y': RC_CHANNEL_LIMITS[SERVO_Y_CHANNEL]['NEUTRAL_PWM']   # Y servo PWM position
}



# SETUP ===========================================================================================================
def manual_control():
    """Use WASD to manually position servos. F to fire 2cm ring. R to exit."""
    global STARTING_POS

    current_x = STARTING_POS['x']
    current_y = STARTING_POS['y']

    print("\n=== Manual Servo Control ===")
    print("W = Up, S = Down, A = Left, D = Right")
    print("F = Fire 2cm ring spray")
    print("R = Exit\n")

    set_position(current_x, current_y)

    while True:
        print(f"Current: X={current_x}, Y={current_y}")
        key = input("Enter command (w/a/s/d/f/r): ").lower().strip()

        if key == 'r':  # Exit
            print("\nExiting manual control.")
            break
        elif key == 'f':  # Fire
            print("\nFiring 2cm ring spray...")
            spray_target()
            print("Done. Returning to manual control.\n")
        elif key == 'w':  # Up
            current_y += MANUAL_STEP
            set_rc_channel(SERVO_Y_CHANNEL, current_y)
        elif key == 's':  # Down
            current_y -= MANUAL_STEP
            set_rc_channel(SERVO_Y_CHANNEL, current_y)
        elif key == 'a':  # Left
            current_x = max(RC_CHANNEL_LIMITS[SERVO_X_CHANNEL]['MIN_PWM'], current_x - MANUAL_STEP)
            set_rc_channel(SERVO_X_CHANNEL, current_x)
        elif key == 'd':  # Right
            current_x = min(RC_CHANNEL_LIMITS[SERVO_X_CHANNEL]['MAX_PWM'], current_x + MANUAL_STEP)
            set_rc_channel(SERVO_X_CHANNEL, current_x)
        else:
            print("Invalid input. Use w/a/s/d/f/r")



# READINGS ========================================================================================================
def get_lidar_distance():
    # TODO: Implement actual LiDAR reading for MAVLink
    return 1.0  # Mock distance in meters



# CONTROL SERVO FUNCTIONS =========================================================================================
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



def spray_2cm_ring(lidar_distance):
    # Spray center point
    set_position(STARTING_POS['x'], STARTING_POS['y'])
    spray_water()

    # Spray rings
    for ring in range(1, RING_STEP + 1):
        ring_radius = (ring / RING_STEP) * TARGET_RADIUS_M

        for angle_index in range(ANGLE_STEP):
            angle = (angle_index / ANGLE_STEP) * 2 * math.pi

            # Calculate position on ring
            point_x = ring_radius * math.cos(angle)
            point_y = ring_radius * math.sin(angle)

            # Convert to RC PWM
            x_pwm, y_pwm = meters_to_rc_pwm(point_x, point_y, lidar_distance)

            # Move to position
            set_position(x_pwm, y_pwm)

            # Spray
            spray_water()



# MAIN ============================================================================================================
def spray_target():

    # Get LiDAR distance
    LIDAR_DISTANCE = get_lidar_distance()

    # Execute spray pattern
    spray_2cm_ring(LIDAR_DISTANCE)

    # Return to starting position
    return_to_starting_pos()



if __name__ == "__main__":
    manual_control()