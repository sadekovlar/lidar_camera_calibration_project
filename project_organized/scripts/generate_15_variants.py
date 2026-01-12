#!/usr/bin/env python3
"""
Генерация 15 вариантов проекции на основе дефолтной fisheye
с различными комбинациями yaw, pitch, z и roll
"""

import argparse
import sys
import numpy as np
from pathlib import Path
import json

from project_pcd_on_image import visualize_projection, load_extrinsic_matrix
import cv2

def apply_euler_adjustment(extrinsic_matrix, yaw_deg=0, pitch_deg=0, roll_deg=0):
    """
    Применяет дополнительные углы Эйлера к матрице экстринсики
    
    Args:
        extrinsic_matrix: исходная матрица 4x4
        yaw_deg: поворот вокруг Z (в градусах)
        pitch_deg: поворот вокруг Y (в градусах)
        roll_deg: поворот вокруг X (в градусах)
    
    Returns:
        новая матрица экстринсики
    """
    # Преобразуем углы в радианы
    yaw = np.radians(yaw_deg)
    pitch = np.radians(pitch_deg)
    roll = np.radians(roll_deg)
    
    # Матрицы поворота (ZYX порядок)
    cy = np.cos(yaw)
    sy = np.sin(yaw)
    cp = np.cos(pitch)
    sp = np.sin(pitch)
    cr = np.cos(roll)
    sr = np.sin(roll)
    
    # Матрица поворота (ZYX порядок)
    R_adjust = np.array([
        [cy * cp, cy * sp * sr - sy * cr, cy * sp * cr + sy * sr],
        [sy * cp, sy * sp * sr + cy * cr, sy * sp * cr - cy * sr],
        [-sp, cp * sr, cp * cr]
    ])
    
    # Применяем к существующей матрице
    R_old = extrinsic_matrix[:3, :3]
    t_old = extrinsic_matrix[:3, 3]
    
    # Новый поворот: R_new = R_old * R_adjust
    R_new = R_old @ R_adjust
    
    # Создаем новую матрицу
    extrinsic_new = np.eye(4, dtype=np.float64)
    extrinsic_new[:3, :3] = R_new
    extrinsic_new[:3, 3] = t_old
    
    return extrinsic_new

def apply_translation_adjustment(extrinsic_matrix, dx=0, dy=0, dz=0):
    """
    Применяет дополнительное смещение к матрице экстринсики
    
    Args:
        extrinsic_matrix: исходная матрица 4x4
        dx, dy, dz: смещение по осям (в метрах)
    
    Returns:
        новая матрица экстринсики
    """
    # Преобразуем смещение в систему камеры
    R = extrinsic_matrix[:3, :3]
    t_old = extrinsic_matrix[:3, 3]
    
    # Смещение в системе лидара
    delta_t = np.array([dx, dy, dz])
    
    # Преобразуем в систему камеры: t_new = t_old + R * delta_t
    t_new = t_old + R @ delta_t
    
    # Создаем новую матрицу
    extrinsic_new = extrinsic_matrix.copy()
    extrinsic_new[:3, 3] = t_new
    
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
    font_scale = 0.6
    color = (255, 255, 255)  # Белый
    thickness = 2
    line_type = cv2.LINE_AA
    
    # Фон для текста (полупрозрачный черный)
    overlay = img.copy()
    y_offset = 20
    for i, line in enumerate(text_lines):
        text_size = cv2.getTextSize(line, font, font_scale, thickness)[0]
        cv2.rectangle(overlay, (10, y_offset - 20), (10 + text_size[0] + 10, y_offset + 10), (0, 0, 0), -1)
        y_offset += 30
    
    # Смешиваем фон с изображением
    alpha = 0.7
    cv2.addWeighted(overlay, alpha, img, 1 - alpha, 0, img)
    
    # Добавляем текст
    y_offset = 20
    for line in text_lines:
        cv2.putText(img, line, (15, y_offset), font, font_scale, color, thickness, line_type)
        y_offset += 30
    
    output_path.parent.mkdir(parents=True, exist_ok=True)
    cv2.imwrite(str(output_path), img)
    return True

def main():
    parser = argparse.ArgumentParser(
        description='Генерация 15 вариантов проекции на основе дефолтной fisheye'
    )
    parser.add_argument('--image', type=str, required=True, help='Путь к изображению')
    parser.add_argument('--pcd', type=str, required=True, help='Путь к PCD файлу')
    parser.add_argument('--camera', type=str, default='left', choices=['left', 'right', 'front'], help='Камера')
    parser.add_argument('--output', type=str, default='variants_15_output', help='Директория для результатов')
    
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
    
    print(f"📸 Генерация 15 вариантов проекции для кадра: {image_path.name}")
    print(f"📁 Выходная директория: {output_dir}")
    
    # Загружаем дефолтную матрицу экстринсики
    print(f"\n🔧 Загрузка дефолтной матрицы экстринсики из /tf_static...")
    extrinsic_default = load_extrinsic_matrix(None, args.camera)
    print(f"✅ Дефолтная матрица загружена")
    
    # Определяем 15 вариантов комбинаций
    # yaw: -45°, -30°, -15°, 0°, +15° (5 вариантов)
    # pitch: -20°, -15°, -10° (3 варианта)
    # z: -0.5 м, -0.3 м, 0 м (3 варианта)
    # roll: 0° или 180° (для половины)
    
    variants = [
        # Варианты 1-5: yaw = -45°
        {"yaw": -45, "pitch": -20, "z": -0.5, "roll": 0},
        {"yaw": -45, "pitch": -15, "z": -0.3, "roll": 0},
        {"yaw": -45, "pitch": -10, "z": 0, "roll": 180},
        {"yaw": -45, "pitch": -15, "z": -0.5, "roll": 180},
        {"yaw": -45, "pitch": -20, "z": -0.3, "roll": 0},
        
        # Варианты 6-10: yaw = -30°, -15°, 0°
        {"yaw": -30, "pitch": -15, "z": -0.3, "roll": 0},
        {"yaw": -30, "pitch": -10, "z": -0.5, "roll": 180},
        {"yaw": -15, "pitch": -20, "z": 0, "roll": 0},
        {"yaw": -15, "pitch": -15, "z": -0.3, "roll": 180},
        {"yaw": 0, "pitch": -20, "z": -0.5, "roll": 0},
        
        # Варианты 11-15: yaw = 0°, +15°
        {"yaw": 0, "pitch": -15, "z": -0.3, "roll": 180},
        {"yaw": 0, "pitch": -10, "z": 0, "roll": 0},
        {"yaw": 15, "pitch": -20, "z": -0.3, "roll": 0},
        {"yaw": 15, "pitch": -15, "z": -0.5, "roll": 180},
        {"yaw": 15, "pitch": -10, "z": -0.3, "roll": 0},
    ]
    
    print(f"\n🔄 Генерация {len(variants)} вариантов...")
    
    results = []
    frame_name = image_path.stem
    camera_suffix = args.camera
    
    for idx, variant in enumerate(variants, 1):
        yaw = variant["yaw"]
        pitch = variant["pitch"]
        z = variant["z"]
        roll = variant["roll"]
        
        variant_name = f"yaw{yaw:+d}_pitch{pitch:+d}_z{z:.1f}_roll{roll}"
        print(f"\n📐 Вариант {idx}/15: {variant_name}")
        
        # Применяем изменения к дефолтной матрице
        extrinsic_modified = extrinsic_default.copy()
        
        # 1. Применяем углы Эйлера (yaw, pitch, roll)
        extrinsic_modified = apply_euler_adjustment(extrinsic_modified, yaw, pitch, roll)
        
        # 2. Применяем смещение по Z
        extrinsic_modified = apply_translation_adjustment(extrinsic_modified, dx=0, dy=0, dz=z)
        
        # Создаем выходной файл
        output_file = output_dir / f"projection_{frame_name}_{camera_suffix}_variant{idx:02d}_{variant_name}.jpg"
        temp_file = output_dir / f"temp_variant{idx:02d}.jpg"
        
        # Создаем визуализацию
        try:
            success = visualize_projection(
                str(image_path),
                str(pcd_path),
                str(temp_file),
                extrinsic_modified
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
            
            # Формируем текст с параметрами
            roll_text = f"{roll}°" if roll != 0 else "off"
            text_lines = [
                f"Variant {idx}/15",
                f"yaw: {yaw:+d}°",
                f"pitch: {pitch:+d}°",
                f"z: {z:.1f}m",
                f"roll: {roll_text}",
                f"Camera: {args.camera}",
                "Fisheye projection"
            ]
            
            if not success:
                text_lines.append("")
                text_lines.append("⚠️  WARNING: No points in bounds")
            
            # Используем абсолютные пути
            temp_file_abs = temp_file.resolve()
            output_file_abs = output_file.resolve()
            add_text_overlay(str(temp_file_abs), str(output_file_abs), text_lines)
            
            if temp_file.exists():
                temp_file.unlink()  # Удаляем временный файл
            
            # Сохраняем статистику
            result = {
                "variant_number": idx,
                "variant_name": variant_name,
                "yaw": yaw,
                "pitch": pitch,
                "z": z,
                "roll": roll,
                "output_file": str(output_file.name),
                "success": success
            }
            results.append(result)
            
            print(f"✅ Сохранено: {output_file.name}")
            
        except Exception as e:
            print(f"❌ Ошибка при обработке {variant_name}: {str(e)}")
            import traceback
            traceback.print_exc()
            results.append({
                "variant_number": idx,
                "variant_name": variant_name,
                "yaw": yaw,
                "pitch": pitch,
                "z": z,
                "roll": roll,
                "output_file": str(output_file.name),
                "success": False,
                "error": str(e)
            })
            continue
    
    # Сохраняем результаты в JSON
    results_file = output_dir / "variants_metadata.json"
    with open(results_file, 'w') as f:
        json.dump({
            "total_variants": len(variants),
            "successful": sum(1 for r in results if r.get("success", False)),
            "failed": sum(1 for r in results if not r.get("success", False)),
            "variants": results
        }, f, indent=2)
    
    print(f"\n✅ Готово!")
    print(f"📊 Всего вариантов: {len(variants)}")
    print(f"✅ Успешно: {sum(1 for r in results if r.get('success', False))}")
    print(f"❌ Неудачно: {sum(1 for r in results if not r.get('success', False))}")
    print(f"📁 Результаты сохранены в: {output_dir}")
    print(f"📄 Метаданные: {results_file}")
    
    return 0

if __name__ == '__main__':
    sys.exit(main())

