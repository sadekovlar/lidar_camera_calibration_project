#!/usr/bin/env python3
"""
Генерация вариантов с уменьшенным pitch и разными значениями yaw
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

def create_extrinsic_matrix(roll, pitch, yaw, translation, camera='left'):
    """
    Создает матрицу экстринсики с заданными параметрами
    
    Args:
        roll: угол поворота вокруг X (в радианах)
        pitch: угол поворота вокруг Y (в радианах)
        yaw: угол поворота вокруг Z (в радианах)
        translation: [x, y, z] или отдельные значения
        camera: 'left' или 'right'
    """
    # Трансляция
    if isinstance(translation, (list, tuple, np.ndarray)):
        if len(translation) == 3:
            x, y, z = translation
        else:
            raise ValueError("Translation must be [x, y, z]")
    else:
        # Если передано одно значение, используем его как z
        x = 0.0
        y = 0.62 if camera == 'left' else -0.62
        z = translation
    
    # Создаем матрицу поворота
    R = euler_to_rotation_matrix(yaw, pitch, roll)
    
    # Создаем матрицу трансформации
    extrinsic = compose_transform(R, np.array([x, y, z]))
    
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
        description='Генерация вариантов с уменьшенным pitch и разными значениями yaw'
    )
    parser.add_argument('--image', type=str, required=True, help='Путь к изображению')
    parser.add_argument('--pcd', type=str, required=True, help='Путь к PCD файлу')
    parser.add_argument('--camera', type=str, default='left', choices=['left', 'right', 'front'], help='Камера')
    parser.add_argument('--output', type=str, default='pitch_yaw_variants_output', help='Директория для результатов')
    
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
    
    print(f"📸 Генерация вариантов с уменьшенным pitch и разными yaw")
    print(f"📁 Кадр: {image_path.name}")
    print(f"📷 Камера: {args.camera}")
    
    # Базовые параметры
    roll = 1.5708   # 90°
    pitch = -0.25  # уменьшен с -0.35 до -0.25
    base_yaw = -1.57  # -90°
    
    # Варианты yaw: ±0.1 от базового
    yaw_variants = [
        base_yaw - 0.1,  # -1.67
        base_yaw,        # -1.57 (базовый)
        base_yaw + 0.1,  # -1.47
    ]
    
    translation = [0.0, 0.62 if args.camera == 'left' else -0.62, 0.5]
    
    print(f"\n📐 Параметры:")
    print(f"   Roll: {roll:.4f} ({np.degrees(roll):.1f}°)")
    print(f"   Pitch: {pitch:.4f} ({np.degrees(pitch):.1f}°) - уменьшен с -0.35")
    print(f"   Yaw варианты: {[f'{y:.4f} ({np.degrees(y):.1f}°)' for y in yaw_variants]}")
    print(f"   Translation: {translation}")
    
    frame_name = image_path.stem
    camera_suffix = args.camera
    
    results = []
    
    for idx, yaw in enumerate(yaw_variants, 1):
        print(f"\n📐 Вариант {idx}/3: yaw = {yaw:.4f} ({np.degrees(yaw):.1f}°)")
        
        # Создаем матрицу экстринсики
        extrinsic = create_extrinsic_matrix(roll, pitch, yaw, translation, args.camera)
        
        print(f"   Матрица создана")
        
        # Создаем выходной файл
        yaw_deg = np.degrees(yaw)
        output_file = output_dir / f"projection_{frame_name}_{camera_suffix}_pitch{np.degrees(pitch):.1f}_yaw{yaw_deg:.1f}.jpg"
        temp_file = output_dir / f"temp_variant{idx}.jpg"
        
        # Создаем визуализацию
        try:
            success = visualize_projection(
                str(image_path),
                str(pcd_path),
                str(temp_file),
                extrinsic
            )
            
            # Если визуализация не удалась, создаем изображение с предупреждением
            if not success or not temp_file.exists():
                print(f"⚠️  Нет точек в границах изображения")
                img = cv2.imread(str(image_path))
                if img is not None:
                    cv2.imwrite(str(temp_file), img)
                else:
                    print(f"❌ Не удалось загрузить исходное изображение")
                    continue
            
            # Добавляем текст с информацией
            text_lines = [
                f"Variant {idx}/3: Pitch/Yaw Adjustment",
                f"Roll: {roll:.4f} ({np.degrees(roll):.1f}°)",
                f"Pitch: {pitch:.4f} ({np.degrees(pitch):.1f}°)",
                f"Yaw: {yaw:.4f} ({np.degrees(yaw):.1f}°)",
                f"Translation: {translation}",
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
            
            results.append({
                "variant": idx,
                "yaw": yaw,
                "yaw_deg": np.degrees(yaw),
                "pitch": pitch,
                "pitch_deg": np.degrees(pitch),
                "output_file": str(output_file.name),
                "success": success
            })
            
            print(f"✅ Сохранено: {output_file.name}")
            
        except Exception as e:
            if temp_file.exists():
                temp_file.unlink()
            print(f"❌ Ошибка: {str(e)}")
            import traceback
            traceback.print_exc()
            continue
    
    print(f"\n✅ Готово!")
    print(f"📊 Создано вариантов: {len(results)}")
    print(f"📁 Результаты сохранены в: {output_dir}")
    
    return 0

if __name__ == '__main__':
    sys.exit(main())

