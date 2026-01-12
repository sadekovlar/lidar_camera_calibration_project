#!/usr/bin/env python3
"""
Тестовая визуализация с исправленными параметрами экстринсики
"""

import argparse
import sys
import numpy as np
from pathlib import Path
import cv2

from project_pcd_on_image import visualize_projection

def euler_to_rotation_matrix(yaw, pitch, roll):
    """Преобразует углы Эйлера (ZYX порядок) в матрицу поворота"""
    cy = np.cos(yaw)
    sy = np.sin(yaw)
    cp = np.cos(pitch)
    sp = np.sin(pitch)
    cr = np.cos(roll)
    sr = np.sin(roll)
    
    R = np.array([
        [cy * cp, cy * sp * sr - sy * cr, cy * sp * cr + sy * sr],
        [sy * cp, sy * sp * sr + cy * cr, sy * sp * cr - cy * sr],
        [-sp, cp * sr, cp * cr]
    ])
    return R

def compose_transform(R, t):
    """Создает матрицу трансформации 4x4 из R и t"""
    T = np.eye(4, dtype=np.float64)
    T[:3, :3] = R
    T[:3, 3] = t
    return T

def create_corrected_extrinsic(camera='left', version='v2'):
    """
    Создает исправленную матрицу экстринсики
    
    version='v1': Первая версия (старая)
    version='v2': Вторая версия (новая) - полный набор шагов
    
    v2 Параметры:
    - Roll: 1.5708 (90°) - разворот, чтобы линия стала горизонтальной
    - Pitch: -0.35 (примерно -20°) - наклонить вниз, чтобы легла на землю
    - Yaw: -1.57 (-90°) - повернуть вид строго влево (если камера слева)
    - Translation: [0.0, 0.62, 0.5] - x=0, y=0.62 (или -0.62 для правой), z=0.5
    """
    if version == 'v2':
        # Новая версия - полный набор шагов
        roll = 1.5708   # 90° - разворот для горизонтальной линии
        pitch = -0.35   # примерно -20° - наклонить вниз
        yaw = -1.57     # -90° - повернуть строго влево
        
        # Трансляция
        if camera == 'right':
            y_translation = -0.62  # Для правой камеры
        else:
            y_translation = 0.62   # Для левой камеры
        
        translation = np.array([0.0, y_translation, 0.5])  # x=0, y=±0.62, z=0.5
    else:
        # Старая версия (v1)
        yaw = np.radians(-90.0)    # -90° (было +90°)
        pitch = np.radians(-30.0)  # -30° (было +34°)
        roll = np.radians(0.0)     # 0° (оставляем)
        
        # Трансляция
        if camera == 'right':
            y_translation = -0.62  # Для правой камеры
        else:
            y_translation = 0.62   # Для левой камеры
        
        translation = np.array([0.0, y_translation, 0.3])  # x=0, y=±0.62, z=0.3
    
    # Создаем матрицу поворота
    R = euler_to_rotation_matrix(yaw, pitch, roll)
    
    # Создаем матрицу трансформации
    extrinsic = compose_transform(R, translation)
    
    return extrinsic

def add_text_overlay(input_path, output_path, text_lines):
    """Добавляет текстовый оверлей на изображение"""
    input_path = Path(input_path)
    output_path = Path(output_path)
    
    if not input_path.is_absolute():
        input_path = Path.cwd() / input_path
    if not output_path.is_absolute():
        output_path = Path.cwd() / output_path
    
    img = cv2.imread(str(input_path))
    if img is None:
        return False
    
    # Параметры текста
    font = cv2.FONT_HERSHEY_SIMPLEX
    font_scale = 0.7
    color = (255, 255, 255)  # Белый
    thickness = 2
    line_type = cv2.LINE_AA
    
    # Фон для текста (полупрозрачный черный)
    overlay = img.copy()
    y_offset = 20
    for i, line in enumerate(text_lines):
        text_size = cv2.getTextSize(line, font, font_scale, thickness)[0]
        cv2.rectangle(overlay, (10, y_offset - 20), (10 + text_size[0] + 10, y_offset + 10), (0, 0, 0), -1)
        y_offset += 35
    
    # Смешиваем фон с изображением
    alpha = 0.7
    cv2.addWeighted(overlay, alpha, img, 1 - alpha, 0, img)
    
    # Добавляем текст
    y_offset = 20
    for line in text_lines:
        cv2.putText(img, line, (15, y_offset), font, font_scale, color, thickness, line_type)
        y_offset += 35
    
    output_path.parent.mkdir(parents=True, exist_ok=True)
    cv2.imwrite(str(output_path), img)
    return True

def main():
    parser = argparse.ArgumentParser(
        description='Тестовая визуализация с исправленными параметрами экстринсики'
    )
    parser.add_argument('--image', type=str, required=True, help='Путь к изображению')
    parser.add_argument('--pcd', type=str, required=True, help='Путь к PCD файлу')
    parser.add_argument('--camera', type=str, default='left', choices=['left', 'right', 'front'], help='Камера')
    parser.add_argument('--output', type=str, default='corrected_extrinsic_output', help='Директория для результатов')
    parser.add_argument('--version', type=str, default='v2', choices=['v1', 'v2'], help='Версия параметров (v1=старая, v2=новая)')
    
    args = parser.parse_args()
    
    image_path = Path(args.image)
    pcd_path = Path(args.pcd)
    output_dir = Path(args.output)
    
    output_dir.mkdir(parents=True, exist_ok=True)
    
    if not image_path.exists():
        print(f"❌ Изображение не найдено: {image_path}")
        sys.exit(1)
    
    if not pcd_path.exists():
        print(f"❌ PCD файл не найден: {pcd_path}")
        sys.exit(1)
    
    print(f"📸 Тестовая визуализация с исправленными параметрами")
    print(f"📁 Кадр: {image_path.name}")
    print(f"📷 Камера: {args.camera}")
    
    # Создаем исправленную матрицу экстринсики
    print(f"\n🔧 Создание исправленной матрицы экстринсики (версия {args.version})...")
    extrinsic_corrected = create_corrected_extrinsic(args.camera, args.version)
    
    print(f"✅ Матрица создана")
    
    if args.version == 'v2':
        print(f"\n📐 Параметры (v2 - полный набор шагов):")
        print(f"   Roll: 1.5708 (90°) - разворот для горизонтальной линии")
        print(f"   Pitch: -0.35 (≈-20°) - наклонить вниз на землю")
        print(f"   Yaw: -1.57 (-90°) - повернуть строго влево")
        print(f"   Translation: [0.0, {extrinsic_corrected[1,3]:.2f}, 0.5]")
    else:
        print(f"\n📐 Параметры (v1):")
        print(f"   Yaw: -90° (было +90°)")
        print(f"   Pitch: -30° (было +34°, теперь смотрит вниз)")
        print(f"   Roll: 0°")
        print(f"   Translation: [0.0, {extrinsic_corrected[1,3]:.2f}, 0.3] (z было 1.75)")
    
    print(f"\n🔗 Матрица экстринсики:")
    print(extrinsic_corrected)
    
    # Создаем выходной файл
    frame_name = image_path.stem
    camera_suffix = args.camera
    
    if args.version == 'v2':
        output_file = output_dir / f"projection_{frame_name}_{camera_suffix}_corrected_v2.jpg"
    else:
        output_file = output_dir / f"projection_{frame_name}_{camera_suffix}_corrected.jpg"
    temp_file = output_dir / "temp_corrected.jpg"
    
    # Создаем визуализацию
    print(f"\n🎨 Создание визуализации...")
    try:
        success = visualize_projection(
            str(image_path),
            str(pcd_path),
            str(temp_file),
            extrinsic_corrected
        )
        
        # Если визуализация не удалась, создаем изображение с предупреждением
        if not success or not temp_file.exists():
            print("⚠️  Нет точек в границах изображения, создаем изображение с предупреждением...")
            img = cv2.imread(str(image_path))
            if img is not None:
                cv2.imwrite(str(temp_file), img)
            else:
                print(f"❌ Не удалось загрузить исходное изображение")
                return 1
        
        # Добавляем текст с информацией
        if args.version == 'v2':
            text_lines = [
                "Corrected Extrinsic Parameters v2",
                f"Roll: 1.5708 (90°) - horizontal",
                f"Pitch: -0.35 (≈-20°) - down",
                f"Yaw: -1.57 (-90°) - left",
                f"Translation: [0.0, {extrinsic_corrected[1,3]:.2f}, 0.5]",
                f"Camera: {args.camera}",
                "Fisheye projection"
            ]
        else:
            text_lines = [
                "Corrected Extrinsic Parameters v1",
                f"Yaw: -90° (was +90°)",
                f"Pitch: -30° (was +34°, looking down)",
                f"Roll: 0°",
                f"Translation: [0.0, {extrinsic_corrected[1,3]:.2f}, 0.3]",
                f"Camera: {args.camera}",
                "Fisheye projection"
            ]
        
        if not success:
            text_lines.append("")
            text_lines.append("⚠️  WARNING: No points in image bounds")
        
        # Используем абсолютные пути
        temp_file_abs = temp_file.resolve()
        output_file_abs = output_file.resolve()
        add_text_overlay(str(temp_file_abs), str(output_file_abs), text_lines)
        
        if temp_file.exists():
            temp_file.unlink()  # Удаляем временный файл
        
        print(f"✅ Сохранено: {output_file.name}")
        print(f"📁 Полный путь: {output_file.absolute()}")
        
    except Exception as e:
        if temp_file.exists():
            temp_file.unlink()
        print(f"❌ Ошибка: {str(e)}")
        import traceback
        traceback.print_exc()
        return 1
    
    return 0

if __name__ == '__main__':
    sys.exit(main())

