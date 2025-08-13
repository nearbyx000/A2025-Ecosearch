import threading
import time
import json
import math
import datetime
import signal
import sys
from drone_control_api import Drone

# --- Configuration ---
DRONE_IP = "192.168.41.80"
FLIGHT_ALTITUDE = 2.0
LOG_INTERVAL = 3
OUTPUT_FILENAME = "flight_telemetry.json"

# --- Global variables for background logging ---
telemetry_data = []
stop_logging_thread = False
client = Drone()
logging_thread = None

# --- Signal handler for graceful shutdown ---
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

# --- Background Task: Telemetry Logger ---
def log_telemetry():
    """
    This function runs in a separate thread. It continuously logs the drone's
    position and orientation at a set interval until the main program signals it to stop.
    """
    print("[Logger] Telemetry logging thread started.")
    while not stop_logging_thread:
        try:
            position = client.get_map_localization()
            orientation = client.get_rpy()
            timestamp = datetime.datetime.now().isoformat()
            
            log_entry = {
                "timestamp": timestamp,
                "position": {"x": position[0], "y": position[1], "z": position[2]},
                "orientation": orientation
            }
            
            telemetry_data.append(log_entry)
            print(f"[Logger] Data logged at {timestamp}")
            
            time.sleep(LOG_INTERVAL)
            
        except Exception as e:
            print(f"[Logger] Error in logging thread: {e}")
            time.sleep(LOG_INTERVAL)
            
    print("[Logger] Telemetry logging thread stopped.")

# --- Main Flight Control Program ---
def main():
    """
    Main function to connect to the drone, execute the flight plan,
    and manage the telemetry logging.
    """
    global stop_logging_thread, logging_thread

    # Register the signal handler
    signal.signal(signal.SIGINT, signal_handler)

    try:
        # 1. Connect to the drone
        print("Connecting to drone...")
        client.connect(DRONE_IP, reset_state=True)

        # 2. Start the background telemetry logger
        logging_thread = threading.Thread(target=log_telemetry)
        logging_thread.start()

        # 3. Execute flight plan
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
        # 4. Stop the logging thread gracefully
        print("Stopping logger...")
        stop_logging_thread = True
        if logging_thread and logging_thread.is_alive():
            logging_thread.join()

        # 5. Save all collected data to a JSON file
        print(f"Saving telemetry data to {OUTPUT_FILENAME}...")
        with open(OUTPUT_FILENAME, "w") as f:
            json.dump(telemetry_data, f, indent=4)
        print("Data saved.")

        # 6. Land and disconnect
        print("Landing...")
        client.landing()
        print("Disconnecting...")
        client.disconnect()


if __name__ == "__main__":
    main()