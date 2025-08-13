from drone_control_api import Drone
import numpy as np
import time
import math
import json
import os

z = 0.5
ang_h = math.radians(60)
ang_v = math.radians(45)
width, height = 640, 480

oil = [] # Инициализируем список для хранения данных об нефтяных пятнах

def save_oil():
    """Сохраняет список обнаруженных нефтяных пятен в файл oil.json."""
    with open("oil.json", "w") as f:
        json.dump(oil, f, indent=2)

def is_new_object(obj_list, x, y, threshold=1.0):
    """Проверяет, является ли объект новым, сравнивая его координаты с существующими."""
    for obj in obj_list:
        if math.hypot(obj["x"] - x, obj["y"] - y) <= threshold:
            return False
    return True

def pixel_to_global(px_x, px_y, x_d, y_d):
    """Преобразует пиксельные координаты объекта в глобальные."""
    delta_x_angle = (px_x - width/2) / width * ang_h
    delta_y_angle = (px_y - height/2) / height * ang_v

    distance_forward = z / math.tan(math.pi/2 - delta_y_angle)
    lateral_offset = math.tan(delta_x_angle) * distance_forward

    x_obj = x_d + distance_forward
    y_obj = y_d + lateral_offset

    return x_obj, y_obj

def process_detections(client, oil):
    """Обрабатывает обнаружения, ищет объекты 'Oil' и добавляет их в список."""
    data = client.get_detections()
    if data and "boxes" in data:
        pose_nav = client.get_nav_pose()
        x_d, y_d = pose_nav[0], pose_nav[1]

        for bbox in data["boxes"]:
            label = bbox["name"]
            px_x = bbox["center"]["x"]
            px_y = bbox["center"]["y"]

            x_obj, y_obj = pixel_to_global(px_x, px_y, x_d, y_d)

            if label == "Oil" and is_new_object(oil, x_obj, y_obj):
                oil.append({"x": x_obj, "y": y_obj})
                print(f"Обнаружено пятно нефти: ({x_obj:.2f}, {y_obj:.2f})")
                save_oil()