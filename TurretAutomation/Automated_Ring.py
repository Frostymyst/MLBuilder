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
WATER_PUMP_RELAY_NUMBER = 0       # Water pump control pin

# Gimbal angle limits (degrees)
GIMBAL_YAW_MIN_DEG = -90.0
GIMBAL_YAW_MAX_DEG = 90.0
GIMBAL_PITCH_MIN_DEG = -45.0
GIMBAL_PITCH_MAX_DEG = 45.0

# Manual Control Settings
MANUAL_STEP_DEG = 2.0      # Angle increment/decrement for WASD manual control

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

            # Convert to gimbal angles
            yaw_deg, pitch_deg = meters_to_gimbal_angles(point_x, point_y, lidar_distance)

            # Move to position
            set_position(yaw_deg, pitch_deg)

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
    pass