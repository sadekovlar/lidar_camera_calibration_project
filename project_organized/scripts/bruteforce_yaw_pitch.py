#!/usr/bin/env python3
"""
Брутфорс всех комбинаций yaw и pitch с генерацией миниатюр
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
    """Создает матрицу экстринсики с заданными параметрами"""
    if isinstance(translation, (list, tuple, np.ndarray)):
        if len(translation) == 3:
            x, y, z = translation
        else:
            raise ValueError("Translation must be [x, y, z]")
    else:
        x = 0.0
        y = 0.62 if camera == 'left' else -0.62
        z = translation
    
    R = euler_to_rotation_matrix(yaw, pitch, roll)
    extrinsic = compose_transform(R, np.array([x, y, z]))
    return extrinsic

def add_text_overlay(input_path, output_path, yaw_deg, pitch_deg):
    """Добавляет текстовый оверлей в левый нижний угол (нормальный размер)"""
    input_path = Path(input_path)
    output_path = Path(output_path)
    
    if not input_path.is_absolute():
        input_path = Path.cwd() / input_path
    if not output_path.is_absolute():
        output_path = Path.cwd() / output_path
    
    img = cv2.imread(str(input_path))
    if img is None:
        return False
    
    # Параметры текста (нормальный размер)
    font = cv2.FONT_HERSHEY_SIMPLEX
    font_scale = 0.7
    color = (255, 255, 255)  # Белый
    thickness = 2
    line_type = cv2.LINE_AA
    
    # Текст в левом нижнем углу
    text = f"yaw={yaw_deg:.0f}, pitch={pitch_deg:.1f}"
    
    # Получаем размер текста
    text_size = cv2.getTextSize(text, font, font_scale, thickness)[0]
    
    # Позиция: левый нижний угол с отступом
    x = 10
    y = img.shape[0] - 10
    
    # Фон для текста (полупрозрачный черный)
    overlay = img.copy()
    cv2.rectangle(overlay, (x - 5, y - text_size[1] - 5), 
                  (x + text_size[0] + 5, y + 5), (0, 0, 0), -1)
    
    # Смешиваем фон с изображением
    alpha = 0.7
    cv2.addWeighted(overlay, alpha, img, 1 - alpha, 0, img)
    
    # Добавляем текст
    cv2.putText(img, text, (x, y), font, font_scale, color, thickness, line_type)
    
    # Сохраняем нормального размера (без изменения размера)
    output_path.parent.mkdir(parents=True, exist_ok=True)
    cv2.imwrite(str(output_path), img)
    return True

def main():
    parser = argparse.ArgumentParser(
        description='Брутфорс всех комбинаций yaw и pitch с генерацией миниатюр'
    )
    parser.add_argument('--image', type=str, required=True, help='Путь к изображению')
    parser.add_argument('--pcd', type=str, required=True, help='Путь к PCD файлу')
    parser.add_argument('--camera', type=str, default='left', choices=['left', 'right', 'front'], help='Камера')
    parser.add_argument('--output', type=str, default='multiple_frames_output_v2', help='Директория для результатов')
    parser.add_argument('--frame', type=int, default=10, help='Номер кадра для имени файла')
    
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
    
    print(f"📸 Брутфорс комбинаций yaw и pitch")
    print(f"📁 Кадр: {image_path.name}")
    print(f"📷 Камера: {args.camera}")
    
    # Параметры экстринсики (roll и z не трогаем)
    roll = 1.5708   # 90° - не трогаем
    z = 0.6        # не трогаем
    translation = [0.0, 0.62 if args.camera == 'left' else -0.62, z]
    
    # Генерируем комбинации: yaw от -80° до -85° (шаг 1°), pitch варьируется
    yaw_range = range(-85, -79, 1)  # -85, -84, -83, -82, -81, -80
    pitch_range = np.arange(-15.0, -7.5, 0.7)  # от -15° до -7.5°, шаг ~0.7°
    
    total_combinations = len(yaw_range) * len(pitch_range)
    print(f"\n🔄 Генерация {total_combinations} комбинаций...")
    print(f"   Yaw: {len(yaw_range)} вариантов ({min(yaw_range)}° до {max(yaw_range)}°, шаг 10°)")
    print(f"   Pitch: {len(pitch_range)} вариантов ({min(pitch_range)}° до {max(pitch_range)}°, шаг 10°)")
    
    results = []
    count = 0
    
    for yaw_deg in yaw_range:
        for pitch_deg in pitch_range:
            count += 1
            yaw = np.radians(yaw_deg)
            pitch = np.radians(pitch_deg)
            
            if count % 50 == 0:
                print(f"   Обработано: {count}/{total_combinations}")
            
            # Создаем матрицу экстринсики
            extrinsic = create_extrinsic_matrix(roll, pitch, yaw, translation, args.camera)
            
            # Создаем выходной файл (нормальный размер)
            output_file = output_dir / f"projection_{args.frame}_{args.camera}_yaw{yaw_deg:+04d}_pitch{pitch_deg:+.1f}.jpg"
            temp_file = output_dir / f"temp_bruteforce_{count}.jpg"
            
            # Создаем визуализацию
            try:
                success = visualize_projection(
                    str(image_path),
                    str(pcd_path),
                    str(temp_file),
                    extrinsic
                )
                
                if not success or not temp_file.exists():
                    # Если визуализация не удалась, создаем изображение с предупреждением
                    img = cv2.imread(str(image_path))
                    if img is not None:
                        cv2.imwrite(str(temp_file), img)
                    else:
                        continue
                
                # Добавляем текст (нормальный размер, без изменения размера)
                add_text_overlay(str(temp_file), str(output_file), yaw_deg, pitch_deg)
                
                if temp_file.exists():
                    temp_file.unlink()
                
                results.append({
                    "yaw": yaw_deg,
                    "pitch": pitch_deg,
                    "output_file": str(output_file.name),
                    "success": success
                })
                
            except Exception as e:
                if temp_file.exists():
                    temp_file.unlink()
                print(f"❌ Ошибка при обработке yaw={yaw_deg}, pitch={pitch_deg}: {str(e)}")
                continue
    
    print(f"\n✅ Готово!")
    print(f"📊 Создано вариантов: {len(results)}")
    print(f"📁 Результаты сохранены в: {output_dir}")
    print(f"📐 Формат файлов: projection_{args.frame}_{args.camera}_yaw±XXX_pitch±X.X.jpg")
    print(f"📏 Размер: нормальный (оригинальный)")
    
    return 0

if __name__ == '__main__':
    sys.exit(main())

