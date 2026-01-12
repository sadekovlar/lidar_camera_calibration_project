#!/usr/bin/env python3
"""
Визуализация с дефолтными значениями + поворот на 320° вокруг Z
"""

import argparse
import sys
import numpy as np
from pathlib import Path

from project_pcd_on_image import visualize_projection

def apply_rotate_z(extrinsic_matrix, angle_degrees):
    """
    Применяет поворот вокруг Z-оси к матрице экстринсики
    
    Args:
        extrinsic_matrix: матрица 4x4
        angle_degrees: угол поворота в градусах
    
    Returns:
        новая матрица экстринсики с примененным поворотом
    """
    angle_rad = np.radians(angle_degrees)
    
    # Матрица поворота вокруг Z-оси
    cos_a = np.cos(angle_rad)
    sin_a = np.sin(angle_rad)
    R_z = np.array([
        [cos_a, -sin_a, 0],
        [sin_a,  cos_a, 0],
        [0,      0,     1]
    ])
    
    # Применяем поворот к матрице экстринсики
    # T_new = T_old * [R_z, 0; 0, 1]
    R_old = extrinsic_matrix[:3, :3]
    t_old = extrinsic_matrix[:3, 3]
    
    # Новый поворот: R_new = R_old * R_z
    R_new = R_old @ R_z
    
    # Создаем новую матрицу
    extrinsic_new = np.eye(4, dtype=np.float64)
    extrinsic_new[:3, :3] = R_new
    extrinsic_new[:3, 3] = t_old
    
    return extrinsic_new

def load_default_extrinsic(camera='left'):
    """Загружает дефолтную матрицу экстринсики из /tf_static"""
    from project_pcd_on_image import load_extrinsic_matrix
    
    # Вычисляем матрицу экстринсики из /tf_static
    extrinsic_default = load_extrinsic_matrix(None, camera)
    return extrinsic_default

def add_text_overlay(input_path, output_path, text_lines):
    """Добавляет текстовый оверлей на изображение"""
    import cv2
    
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
    
    cv2.imwrite(str(output_path), img)
    return True

def main():
    parser = argparse.ArgumentParser(description='Визуализация с дефолтными значениями + rotate_z_320')
    parser.add_argument('--image', type=str, required=True, help='Путь к изображению')
    parser.add_argument('--pcd', type=str, required=True, help='Путь к PCD файлу')
    parser.add_argument('--camera', type=str, default='left', choices=['left', 'right', 'front'], help='Камера')
    parser.add_argument('--output', type=str, default='default_extrinsic_output', help='Директория для результатов')
    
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
    
    print(f"📸 Визуализация с дефолтными значениями + rotate_z_320 для кадра: {image_path.name}")
    
    # Загружаем дефолтную матрицу
    extrinsic_default = load_default_extrinsic(args.camera)
    print(f"✅ Дефолтная матрица загружена (из /tf_static)")
    
    # Применяем поворот на 320° вокруг Z
    extrinsic_rotated = apply_rotate_z(extrinsic_default, 320.0)
    print(f"✅ Применен поворот на 320° вокруг Z-оси")
    print(f"🔗 Матрица экстринсики (после rotate_z_320):")
    print(extrinsic_rotated)
    
    # Создаем выходной файл
    frame_name = image_path.stem
    image_path_str = str(args.image)
    if 'right' in image_path_str.lower() or args.camera == 'right':
        camera_suffix = 'right'
    elif 'left' in image_path_str.lower() or args.camera == 'left':
        camera_suffix = 'left'
    else:
        camera_suffix = ''
    
    if '_' in frame_name and frame_name.replace('_', '').replace('.', '').isdigit():
        if camera_suffix:
            output_file = output_dir / f"projection_{frame_name}_{camera_suffix}_default_rotate_z_320.jpg"
        else:
            output_file = output_dir / f"projection_{frame_name}_default_rotate_z_320.jpg"
    else:
        if camera_suffix:
            output_file = output_dir / f"projection_{frame_name}_{camera_suffix}_default_rotate_z_320.jpg"
        else:
            output_file = output_dir / f"projection_{frame_name}_default_rotate_z_320.jpg"
    
    temp_file = output_dir / "temp_rotate320.jpg"
    
    # Создаем визуализацию
    print(f"\n🎨 Создание визуализации...")
    import cv2
    
    try:
        success = visualize_projection(
            str(image_path),
            str(pcd_path),
            str(temp_file),
            extrinsic_rotated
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
        text_lines = [
            "Default Extrinsic from /tf_static",
            "Applied: rotate_z_320 (+320° around Z)",
            f"Camera: {args.camera}",
            "Using fisheye projection model"
        ]
        
        if not success:
            text_lines.append("")
            text_lines.append("⚠️  WARNING: No points in image bounds")
        
        add_text_overlay(temp_file, output_file, text_lines)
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

