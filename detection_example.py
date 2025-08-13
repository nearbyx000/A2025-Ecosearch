from drone_control_api import Drone
import datetime
import cv2
import time
import os
import json
import math


def cb(msg):
    global break_flag
    break_flag = True

def save_localisation():
    with open("localisation_data", "w") as f:
        json.dump(client.get_map_localization, f, indent=2)
        json.dump(client.get_rpy, f, indent=2)

ip = "192.168.41.80"
z = 2.0

result = []

# if not os.path.exists("localisation_data.json"):
#     with open("localisation_data.json", "w") as f:
#         json.dump([], f)

client = Drone()


print(client.connect(ip, reset_state=True))
print(client.takeoff())
client.set_height(z)

break_flag = False

print(client.get_map_localization())
print(client.get_rpy())
save_localisation()

client.go_to_xy_map(2.0, 2.0)
print(client.get_map_localization())
print(client.get_rpy())
save_localisation()

client.go_to_xy_map(-2.0, 2.0)
print(client.get_map_localization())
print(client.get_rpy())
save_localisation()

client.go_to_xy_map(-2.0, -2.0)
print(client.get_map_localization())
print(client.get_rpy())
save_localisation()

client.go_to_xy_map(2.0, -2.0)
print(client.get_map_localization())
print(client.get_rpy())
save_localisation()

client.set_yaw(math.radians(90))
print(client.get_map_localization())
print(client.get_rpy())
save_localisation()

client.go_to_xy_map(0.0, 0.0)
print(client.get_map_localization())
print(client.get_rpy())
save_localisation()

# while not break_flag:
#     data = client.get_detections()
#     if data:
#         for bbox in data:
#             if bbox["name"] == "Oil":
#                 pose = client.get_map_localization()
#                 result.append(pose)
#                 print(pose)
#     time.sleep(0.05)

print(result)

print(client.landing())

print(client.disconnect())
