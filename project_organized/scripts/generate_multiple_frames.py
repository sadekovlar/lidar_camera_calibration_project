#!/usr/bin/env python3
"""
Генерация визуализаций для нескольких кадров с одинаковыми параметрами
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
    
    font = cv2.FONT_HERSHEY_SIMPLEX
    font_scale = 0.7
    color = (255, 255, 255)
    thickness = 2
    line_type = cv2.LINE_AA
    
    overlay = img.copy()
    y_offset = 20
    for i, line in enumerate(text_lines):
        text_size = cv2.getTextSize(line, font, font_scale, thickness)[0]
        cv2.rectangle(overlay, (10, y_offset - 20), (10 + text_size[0] + 10, y_offset + 10), (0, 0, 0), -1)
        y_offset += 35
    
    alpha = 0.7
    cv2.addWeighted(overlay, alpha, img, 1 - alpha, 0, img)
    
    y_offset = 20
    for line in text_lines:
        cv2.putText(img, line, (15, y_offset), font, font_scale, color, thickness, line_type)
        y_offset += 35
    
    output_path.parent.mkdir(parents=True, exist_ok=True)
    cv2.imwrite(str(output_path), img)
    return True

def main():
    parser = argparse.ArgumentParser(
        description='Генерация визуализаций для нескольких кадров с одинаковыми параметрами'
    )
    parser.add_argument('--data-dir', type=str, required=True, help='Директория с данными (multi_scene)')
    parser.add_argument('--camera', type=str, default='left', choices=['left', 'right', 'front'], help='Камера')
    parser.add_argument('--output', type=str, default='multiple_frames_output', help='Директория для результатов')
    parser.add_argument('--frames', type=str, default=None, help='Список кадров через запятую (например: 0,5,10,15,20) или "auto" для автоматического выбора')
    parser.add_argument('--yaw', type=float, default=-1.57, help='Yaw в радианах (по умолчанию -1.57 = -90°)')
    
    args = parser.parse_args()
    
    data_dir = Path(args.data_dir)
    output_dir = Path(args.output)
    
    output_dir.mkdir(parents=True, exist_ok=True)
    
    # Определяем пути к изображениям и PCD
    image_dir = data_dir / args.camera / "image"
    # Проверяем разные возможные пути к PCD
    possible_pcd_dirs = [
        data_dir / "lidar",
        data_dir / args.camera / "pcd",
        data_dir.parent / "lidar" if data_dir.parent.exists() else None,
    ]
    pcd_dir = None
    for pcd_path in possible_pcd_dirs:
        if pcd_path and pcd_path.exists():
            pcd_dir = pcd_path
            break
    
    if pcd_dir is None:
        # Пробуем найти PCD рядом с изображениями
        pcd_dir = image_dir.parent / "pcd"
        if not pcd_dir.exists():
            print(f"⚠️  PCD директория не найдена, пробуем использовать путь рядом с изображениями")
            pcd_dir = image_dir.parent / "pcd"
    
    if not image_dir.exists():
        print(f"❌ Директория с изображениями не найдена: {image_dir}")
        sys.exit(1)
    
    if pcd_dir is None or not pcd_dir.exists():
        print(f"❌ Директория с PCD не найдена")
        print(f"   Проверенные пути:")
        for p in possible_pcd_dirs:
            if p:
                print(f"     - {p} ({'существует' if p.exists() else 'не существует'})")
        print(f"     - {image_dir.parent / 'pcd'} ({'существует' if (image_dir.parent / 'pcd').exists() else 'не существует'})")
        sys.exit(1)
    
    print(f"✅ PCD директория найдена: {pcd_dir}")
    
    # Получаем список доступных кадров
    available_frames = sorted([int(f.stem) for f in image_dir.glob("*.bmp") if f.stem.isdigit()])
    
    if len(available_frames) == 0:
        print(f"❌ Не найдено изображений в {image_dir}")
        sys.exit(1)
    
    print(f"📸 Найдено кадров: {len(available_frames)}")
    print(f"📁 Диапазон: {min(available_frames)} - {max(available_frames)}")
    
    # Выбираем кадры
    if args.frames:
        if args.frames == "auto":
            # Автоматически выбираем 5 равномерно распределенных кадров
            if len(available_frames) >= 5:
                step = len(available_frames) // 5
                selected_frames = [available_frames[i * step] for i in range(5)]
            else:
                selected_frames = available_frames[:5]
        else:
            # Парсим список кадров
            selected_frames = [int(f.strip()) for f in args.frames.split(',')]
            selected_frames = [f for f in selected_frames if f in available_frames]
    else:
        # По умолчанию берем первые 5 доступных
        selected_frames = available_frames[:5]
    
    if len(selected_frames) == 0:
        print(f"❌ Не найдено подходящих кадров")
        sys.exit(1)
    
    print(f"\n🎯 Выбрано кадров для обработки: {len(selected_frames)}")
    print(f"   Кадры: {selected_frames}")
    
    # Параметры экстринсики
    roll = 1.5708   # 90°
    pitch = -0.2   # -11.5° (слегка вверх, уменьшен с -0.25)
    yaw = args.yaw  # -1.57 (-90°) по умолчанию
    
    translation = [0.0, 0.62 if args.camera == 'left' else -0.62, 0.6]  # z=0.6 (поднят с 0.5)
    
    print(f"\n📐 Параметры экстринсики:")
    print(f"   Roll: {roll:.4f} ({np.degrees(roll):.1f}°)")
    print(f"   Pitch: {pitch:.4f} ({np.degrees(pitch):.1f}°)")
    print(f"   Yaw: {yaw:.4f} ({np.degrees(yaw):.1f}°)")
    print(f"   Translation: {translation}")
    
    # Создаем матрицу экстринсики один раз
    extrinsic = create_extrinsic_matrix(roll, pitch, yaw, translation, args.camera)
    
    results = []
    
    for frame_num in selected_frames:
        print(f"\n📐 Обработка кадра {frame_num}...")
        
        image_path = image_dir / f"{frame_num}.bmp"
        pcd_path = pcd_dir / f"{frame_num}.pcd"
        
        if not image_path.exists():
            print(f"⚠️  Изображение не найдено: {image_path}")
            continue
        
        if not pcd_path.exists():
            print(f"⚠️  PCD не найден: {pcd_path}")
            continue
        
        # Создаем выходной файл
        yaw_deg = np.degrees(yaw)
        output_file = output_dir / f"projection_{frame_num}_{args.camera}_pitch{np.degrees(pitch):.1f}_yaw{yaw_deg:.1f}.jpg"
        temp_file = output_dir / f"temp_frame_{frame_num}.jpg"
        
        # Создаем визуализацию
        try:
            success = visualize_projection(
                str(image_path),
                str(pcd_path),
                str(temp_file),
                extrinsic
            )
            
            if not success or not temp_file.exists():
                print(f"⚠️  Нет точек в границах изображения для кадра {frame_num}")
                img = cv2.imread(str(image_path))
                if img is not None:
                    cv2.imwrite(str(temp_file), img)
                else:
                    print(f"❌ Не удалось загрузить изображение")
                    continue
            
            # Добавляем текст с информацией
            text_lines = [
                f"Frame {frame_num}",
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
            
            temp_file_abs = temp_file.resolve()
            output_file_abs = output_file.resolve()
            add_text_overlay(str(temp_file_abs), str(output_file_abs), text_lines)
            
            if temp_file.exists():
                temp_file.unlink()
            
            results.append({
                "frame": frame_num,
                "output_file": str(output_file.name),
                "success": success
            })
            
            print(f"✅ Сохранено: {output_file.name}")
            
        except Exception as e:
            if temp_file.exists():
                temp_file.unlink()
            print(f"❌ Ошибка при обработке кадра {frame_num}: {str(e)}")
            import traceback
            traceback.print_exc()
            continue
    
    print(f"\n✅ Готово!")
    print(f"📊 Обработано кадров: {len(results)}")
    print(f"📁 Результаты сохранены в: {output_dir}")
    
    return 0

if __name__ == '__main__':
    sys.exit(main())

