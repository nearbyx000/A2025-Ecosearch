import threading
import time
import json
import math
import datetime
import signal
import sys
import numpy as np
import cv2
from drone_control_api import Drone

# Configuration
DRONE_IP = "192.168.41.80"
CAMERA_PARAMS_FILENAME = "camera_params.json"
FLIGHT_ALTITUDE = 2.0
LOG_INTERVAL_SEC = 0.5 # Interval for the logging thread to check for new data
OUTPUT_TELEMETRY_FILENAME = "flight_telemetry.json"
OUTPUT_BLOBS_FILENAME = "oil_blob_locations.json"
OUTPUT_RAW_BLOBS_FILENAME = "raw_oil_detections.json" # New file for raw data
CAM_OFFSET_X = 0.14 # Camera's physical offset from the drone's center in meters
BLOB_COMBINE_RADIUS = 0.2 # Radius in meters to combine closely located blobs
MIN_ALTITUDE = 1.0 # Minimum altitude for valid detection
MAX_PITCH_ROLL_RAD = math.radians(5) # Maximum acceptable pitch/roll angle in radians (5 degrees)
SMOOTHING_WEIGHT = 0.2 # Weight for the new detection in the weighted average (0.0 to 1.0)

# Localization Constraints
MAX_X_POS = 4.0
MIN_X_POS = -4.0
MAX_Y_POS = 4.0
MIN_Y_POS = -4.0

# Global variables for background logging and camera parameters
telemetry_data = []
oil_blob_data = []
raw_oil_detections = [] # New list for raw detections
stop_logging_thread = False
client = Drone()
logging_thread = None
initial_yaw = 0.0

# Initializing camera parameters
# These are the calibrated intrinsic and distortion matrices for the camera.
K_MATRIX = np.array([
    [4.8050306563246062e+02, 0, 3.2795650986671677e+02],
    [0, 4.7947904092273950e+02, 2.3974048148295319e+02],
    [0, 0, 1]
])
DIST_COEFFS = np.array([-3.7376179439012602e-01, 1.4950944626490301e-01,
                        -3.5389969511980001e-03, -2.0541207419399999e-04, 0])
IMAGE_WIDTH_PX = 640.0
IMAGE_HEIGHT_PX = 480.0

# C++ to Python coordinate conversion functions
def px_to_cam_undistort(u, v, h):
    """
    Projects a pixel coordinate to the camera's local ground plane using undistortion.
    The logic is a Python translation of a C++ function.
    """
    # Create a single-point array for undistortion
    src = np.array([[[u, v]]], dtype=np.float32)
    
    # Undistort the points
    undist = cv2.undistortPoints(src, K_MATRIX, DIST_COEFFS, P=K_MATRIX)[0][0]
    x_u = undist[0]
    y_u = undist[1]

    # Map to camera frame coordinates
    # Your specific mapping: y_u -> Xc, x_u -> Yc with negation
    Xc = -y_u * h
    Yc = -x_u * h
    
    return Xc, Yc

def cam_to_world(cam_x, cam_y, drone_x, drone_y, drone_yaw):
    """
    Transforms a point from the camera frame to the world frame.
    This function is a Python translation of a C++ function.
    """
    cos_yaw = math.cos(drone_yaw)
    sin_yaw = math.sin(drone_yaw)

    # First, rotate the camera point
    rotated_x = cam_x * cos_yaw - cam_y * sin_yaw
    rotated_y = cam_x * sin_yaw + cam_y * cos_yaw

    # Next, apply the drone's position and the camera offset
    drone_x_offset = drone_x + CAM_OFFSET_X * cos_yaw
    drone_y_offset = drone_y + CAM_OFFSET_X * sin_yaw

    world_x = rotated_x + drone_x_offset
    world_y = rotated_y + drone_y_offset

    return world_x, world_y

# Signal handler for graceful shutdown
def signal_handler(sig, frame):
    """
    Handles Ctrl+C signal to stop the drone and logging gracefully.
    """
    print("\n[Signal Handler] Ctrl+C detected. Initiating graceful shutdown...")
    global stop_logging_thread
    stop_logging_thread = True

    # Wait for the logging thread to finish
    if logging_thread and logging_thread.is_alive():
        logging_thread.join()
    
    # Save all collected data to JSON files
    try:
        print(f"Saving telemetry data to {OUTPUT_TELEMETRY_FILENAME}...")
        with open(OUTPUT_TELEMETRY_FILENAME, "w") as f:
            json.dump(telemetry_data, f, indent=4)
        print("Telemetry data saved.")

        print(f"Saving oil blob locations to {OUTPUT_BLOBS_FILENAME}...")
        with open(OUTPUT_BLOBS_FILENAME, "w") as f:
            json.dump(oil_blob_data, f, indent=4)
        print("Oil blob data saved.")

        print(f"Saving raw oil detections to {OUTPUT_RAW_BLOBS_FILENAME}...")
        with open(OUTPUT_RAW_BLOBS_FILENAME, "w") as f:
            json.dump(raw_oil_detections, f, indent=4)
        print("Raw oil detections saved.")

    except Exception as e:
        print(f"[Signal Handler] Error saving data: {e}")

    # Land the drone and disconnect
    try:
        print("[Signal Handler] Landing drone...")
        client.landing()
        print("[Signal Handler] Disconnecting from drone...")
        client.disconnect()
        print("[Signal Handler] Disconnected.")
    except Exception as e:
        print(f"[Signal Handler] Error during landing/disconnect: {e}")

    print("[Signal Handler] Shutdown complete. Exiting.")
    sys.exit(0)

# Background Task: Combined Logger
def log_telemetry_and_blobs():
    """
    This function runs in a single background thread. It continuously logs
    telemetry data and checks for oil blobs, logging them if found.
    """
    print("[Logger] Combined telemetry and detection thread started.")
    global oil_blob_data, telemetry_data, raw_oil_detections
    while not stop_logging_thread:
        try:
            # Get and log current drone telemetry
            position = client.get_map_localization()
            orientation = client.get_rpy()
            drone_x, drone_y, drone_z = position[0], position[1], position[2]
            timestamp = datetime.datetime.now().isoformat()

            telemetry_data.append({
                "timestamp": timestamp,
                "position": {"x": drone_x, "y": drone_y, "z": drone_z},
                "orientation": orientation
            })
            
            # Check localization constraints and new conditions
            if not (MIN_X_POS <= drone_x <= MAX_X_POS and MIN_Y_POS <= drone_y <= MAX_Y_POS):
                print(f"[Logger] Drone outside defined boundaries: ({drone_x:.2f}, {drone_y:.2f})")
                time.sleep(LOG_INTERVAL_SEC)
                continue
            
            # Check for pitch, roll, and altitude validity
            if abs(orientation[0]) > MAX_PITCH_ROLL_RAD or abs(orientation[1]) > MAX_PITCH_ROLL_RAD or drone_z < MIN_ALTITUDE:
                print(f"[Logger] Ignoring detection due to invalid orientation (pitch: {math.degrees(orientation[0]):.2f} deg, roll: {math.degrees(orientation[1]):.2f} deg) or low altitude ({drone_z:.2f} m).")
                time.sleep(LOG_INTERVAL_SEC)
                continue

            # Yaw is relative to launch, so we add the initial yaw for an absolute value.
            drone_yaw = initial_yaw + orientation[2]

            # Get detections from the neural network
            detections = client.get_detections()
            
            if detections and "boxes" in detections:
                for box in detections["boxes"]:
                    # Check for the "Oil" label
                    if box["name"] != "Oil":
                        continue
                    
                    # Get pixel coordinates of the detected oil blob
                    px_x = box["center"]["x"]
                    px_y = box["center"]["y"]
                    
                    # Compute world coordinates
                    cam_x, cam_y = px_to_cam_undistort(px_x, px_y, drone_z)
                    world_x, world_y = cam_to_world(cam_x, cam_y, drone_x, drone_y, drone_yaw)
                    
                    # Log the raw detection to the new file
                    raw_oil_detections.append({
                        "timestamp": timestamp,
                        "world_coords": {"x": world_x, "y": world_y},
                        "drone_pose": {
                            "x": drone_x, "y": drone_y, "z": drone_z, "yaw": drone_yaw
                        }
                    })

                    # Check for nearby existing blobs for smoothing
                    is_new_blob = True
                    for blob in oil_blob_data:
                        # Calculate distance between current detection and existing blob
                        dist = math.sqrt((world_x - blob["world_coords"]["x"])**2 + (world_y - blob["world_coords"]["y"])**2)
                        
                        if dist < BLOB_COMBINE_RADIUS:
                            # It's the same blob, update coordinates using a weighted average
                            blob["world_coords"]["x"] = (1 - SMOOTHING_WEIGHT) * blob["world_coords"]["x"] + SMOOTHING_WEIGHT * world_x
                            blob["world_coords"]["y"] = (1 - SMOOTHING_WEIGHT) * blob["world_coords"]["y"] + SMOOTHING_WEIGHT * world_y
                            blob["timestamp"] = timestamp
                            blob["count"] += 1
                            print(f"[Logger] Updated existing oil blob at ({blob['world_coords']['x']:.2f}, {blob['world_coords']['y']:.2f})")
                            is_new_blob = False
                            break
                    
                    # If it's a new blob, log it
                    if is_new_blob:
                        blob_entry = {
                            "timestamp": timestamp,
                            "world_coords": {"x": world_x, "y": world_y},
                            "count": 1 # Start a new count
                        }
                        oil_blob_data.append(blob_entry)
                        print(f"[Logger] New oil blob found at ({world_x:.2f}, {world_y:.2f})")
            
            time.sleep(LOG_INTERVAL_SEC)
            
        except Exception as e:
            print(f"[Logger] Error in logging thread: {e}")
            time.sleep(LOG_INTERVAL_SEC)

    print("[Logger] Telemetry and detection thread stopped.")

# Main Flight Control Program
def main():
    """
    Main function to connect to the drone, execute the flight plan,
    and manage the combined logging.
    """
    global stop_logging_thread, logging_thread, initial_yaw

    # Register the signal handler for a graceful shutdown
    signal.signal(signal.SIGINT, signal_handler)

    try:
        print("Connecting to drone...")
        client.connect(DRONE_IP, reset_state=True)
        # Get the initial yaw after connecting, before any rotation
        initial_orientation = client.get_rpy()
        initial_yaw = initial_orientation[2]
        
        # Start the background logging thread
        print("Starting combined telemetry and detection thread...")
        logging_thread = threading.Thread(target=log_telemetry_and_blobs)
        logging_thread.start()

        # Execute flight plan
        print("Taking off...")
        client.takeoff()
        client.set_height(FLIGHT_ALTITUDE)
        time.sleep(5)

        print("Executing flight path...")
        client.go_to_xy_map(2.0, 2.0)
        client.go_to_xy_map(-2.0, 2.0)
        client.go_to_xy_map(-2.0, -2.0)
        client.go_to_xy_map(2.0, -2.0)

        print("Rotating...")
        client.set_yaw(math.radians(90))

        print("Returning to home position...")
        client.go_to_xy_map(0.0, 0.0)

        print("Flight plan complete. Preparing to land.")

    except Exception as e:
        print(f"An error occurred during flight: {e}")

    finally:
        # Signal thread to stop and save data gracefully
        signal_handler(signal.SIGINT, None)

if __name__ == "__main__":
    main()
