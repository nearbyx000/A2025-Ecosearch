from ultralytics import YOLO

# Загружаем вашу обученную модель
model = YOLO('best.pt')

# Путь к изображению, которое вы хотите обработать
image_path = 'image.jpg'

# Запускаем предсказание на одном изображении
results = model(image_path)

# Обработка результатов
for r in results:
    im_array = r.plot()  # Строим ограничивающие рамки на изображении

    # Сохраняем изображение с результатами
    import cv2
    cv2.imwrite('result_image.jpg', im_array)

print("Обработка завершена. Изображение с результатами сохранено как 'result_image.jpg'")