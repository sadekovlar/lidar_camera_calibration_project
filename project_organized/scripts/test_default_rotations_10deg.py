#!/usr/bin/env python3
"""
Тестирование всех поворотов вокруг Z-оси с шагом 10° для дефолтной матрицы экстринсики
Создает визуализации для каждого варианта
"""

import argparse
import sys
import numpy as np
from pathlib import Path
import json

from project_pcd_on_image import visualize_projection, load_extrinsic_matrix
import cv2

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
    R_old = extrinsic_matrix[:3, :3]
    t_old = extrinsic_matrix[:3, 3]
    
    # Новый поворот: R_new = R_old * R_z
    R_new = R_old @ R_z
    
    # Создаем новую матрицу
    extrinsic_new = np.eye(4, dtype=np.float64)
    extrinsic_new[:3, :3] = R_new
    extrinsic_new[:3, 3] = t_old
    
    return extrinsic_new

def add_text_overlay(input_path, output_path, text_lines):
    """Добавляет текстовый оверлей на изображение"""
    input_path = Path(input_path)
    output_path = Path(output_path)
    
    # Если пути относительные, делаем их абсолютными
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
        description='Тестирование всех поворотов вокруг Z-оси с шагом 10° для дефолтной матрицы'
    )
    parser.add_argument('--image', type=str, required=True, help='Путь к изображению')
    parser.add_argument('--pcd', type=str, required=True, help='Путь к PCD файлу')
    parser.add_argument('--camera', type=str, default='left', choices=['left', 'right', 'front'], help='Камера')
    parser.add_argument('--output', type=str, default='default_rotations_10deg_output', help='Директория для результатов')
    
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
    
    print(f"📸 Тестирование поворотов вокруг Z-оси для кадра: {image_path.name}")
    print(f"📁 Выходная директория: {output_dir}")
    
    # Загружаем дефолтную матрицу экстринсики
    print(f"\n🔧 Загрузка дефолтной матрицы экстринсики из /tf_static...")
    extrinsic_default = load_extrinsic_matrix(None, args.camera)
    print(f"✅ Дефолтная матрица загружена")
    
    # Генерируем все варианты поворотов (0°, 10°, 20°, ..., 350°)
    angles = list(range(0, 360, 10))  # [0, 10, 20, ..., 350]
    print(f"\n🔄 Генерация {len(angles)} вариантов поворотов...")
    
    results = []
    frame_name = image_path.stem
    camera_suffix = args.camera
    
    for angle in angles:
        variant_name = f"rotate_z_{angle}"
        print(f"\n📐 Обработка варианта: {variant_name} ({angle}°)")
        
        # Применяем поворот
        extrinsic_rotated = apply_rotate_z(extrinsic_default, angle)
        
        # Создаем выходной файл
        output_file = output_dir / f"projection_{frame_name}_{camera_suffix}_{variant_name}.jpg"
        temp_file = output_dir / f"temp_{variant_name}.jpg"
        
        # Создаем визуализацию
        try:
            success = visualize_projection(
                str(image_path),
                str(pcd_path),
                str(temp_file),
                extrinsic_rotated
            )
            
            # Если визуализация не удалась, создаем изображение с предупреждением
            if not success or not temp_file.exists():
                print(f"⚠️  Нет точек в границах изображения для {variant_name}")
                img = cv2.imread(str(image_path))
                if img is not None:
                    cv2.imwrite(str(temp_file), img)
                else:
                    print(f"❌ Не удалось загрузить исходное изображение")
                    continue
            
            # Добавляем текст с информацией
            text_lines = [
                f"Default Extrinsic + rotate_z_{angle}",
                f"Rotation: {angle}° around Z-axis",
                f"Camera: {args.camera}",
                "Using fisheye projection model"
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
            
            # Сохраняем статистику
            result = {
                "variant": variant_name,
                "angle": angle,
                "output_file": str(output_file.name),
                "success": success
            }
            results.append(result)
            
            print(f"✅ Сохранено: {output_file.name}")
            
        except Exception as e:
            print(f"❌ Ошибка при обработке {variant_name}: {str(e)}")
            import traceback
            traceback.print_exc()
            # Все равно сохраняем информацию об ошибке
            results.append({
                "variant": variant_name,
                "angle": angle,
                "output_file": str(output_file.name),
                "success": False,
                "error": str(e)
            })
            continue
    
    # Сохраняем результаты в JSON
    results_file = output_dir / "results.json"
    with open(results_file, 'w') as f:
        json.dump({
            "total_variants": len(angles),
            "successful": sum(1 for r in results if r.get("success", False)),
            "failed": sum(1 for r in results if not r.get("success", False)),
            "results": results
        }, f, indent=2)
    
    print(f"\n✅ Готово!")
    print(f"📊 Всего вариантов: {len(angles)}")
    print(f"✅ Успешно: {sum(1 for r in results if r.get('success', False))}")
    print(f"❌ Неудачно: {sum(1 for r in results if not r.get('success', False))}")
    print(f"📁 Результаты сохранены в: {output_dir}")
    print(f"📄 Метаданные: {results_file}")
    
    return 0

if __name__ == '__main__':
    sys.exit(main())

