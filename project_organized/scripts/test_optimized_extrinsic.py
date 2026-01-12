#!/usr/bin/env python3
"""
Тестирование оптимизированной матрицы экстринсики на разных кадрах левой камеры
"""

import argparse
import sys
import numpy as np
import cv2
from pathlib import Path
import yaml

try:
    import open3d as o3d
    OPEN3D_AVAILABLE = True
except ImportError:
    OPEN3D_AVAILABLE = False

def read_pcd_manual(pcd_path):
    """Читает PCD файл вручную (если open3d недоступен)"""
    points = []
    with open(pcd_path, 'r') as f:
        lines = f.readlines()
        data_start = False
        for line in lines:
            if line.startswith('DATA'):
                data_start = True
                continue
            if data_start and line.strip() and not line.startswith('#'):
                parts = line.strip().split()
                if len(parts) >= 3:
                    try:
                        x, y, z = float(parts[0]), float(parts[1]), float(parts[2])
                        points.append([x, y, z])
                    except:
                        continue
    return np.array(points)

def read_pcd(pcd_path):
    """Читает PCD файл и возвращает массив точек"""
    if OPEN3D_AVAILABLE:
        pcd = o3d.io.read_point_cloud(str(pcd_path))
        points = np.asarray(pcd.points)
        return points
    else:
        return read_pcd_manual(pcd_path)

def load_optimized_extrinsic_matrix(yaml_path):
    """Загружает оптимизированную матрицу экстринсики из YAML файла"""
    with open(yaml_path, 'r') as f:
        data = yaml.safe_load(f)
    
    matrix_rows = data['extrinsic_matrix']
    extrinsic = np.array(matrix_rows, dtype=np.float64)
    
    print(f"✅ Загружена оптимизированная матрица экстринсики:")
    print(f"   Translation: [{extrinsic[0,3]:.3f}, {extrinsic[1,3]:.3f}, {extrinsic[2,3]:.3f}]")
    
    return extrinsic

def project_points_fisheye(points_3d, camera_matrix, dist_coeffs, r_vec, t_vec):
    """
    Проецирует 3D точки на 2D плоскость используя fisheye модель
    
    Использует cv2.fisheye.projectPoints:
    - points_3d: точки лидара в системе координат лидара
    - r_vec: вектор поворота (Rodrigues) из R матрицы экстринсики
    - t_vec: вектор трансляции [tx, ty, tz] из экстринсики
    - camera_matrix: матрица камеры K (3×3)
    - dist_coeffs: коэффициенты дисторсии [k1, k2, k3, k4]
    """
    # Преобразуем точки в формат OpenCV (N×1×3)
    points_cv = points_3d.reshape(-1, 1, 3).astype(np.float64)
    
    # Проецируем точки используя fisheye модель
    # cv2.fisheye.projectPoints возвращает кортеж (projected_points, jacobian)
    points_2d, _ = cv2.fisheye.projectPoints(
        points_cv,
        r_vec,
        t_vec,
        camera_matrix,
        dist_coeffs
    )
    
    # Преобразуем результат в формат (N×2)
    return points_2d.reshape(-1, 2)

def visualize_projection(image_path, pcd_path, output_path, extrinsic_matrix):
    """Визуализирует проекцию точек PCD на изображение с оптимизированной матрицей"""
    
    # Загружаем изображение
    print(f"📷 Загрузка изображения: {image_path}")
    image = cv2.imread(str(image_path))
    if image is None:
        print(f"❌ Не удалось загрузить изображение: {image_path}")
        return False
    
    image_height, image_width = image.shape[:2]
    print(f"   Разрешение: {image_width} x {image_height}")
    
    # Загружаем PCD
    print(f"☁️  Загрузка облака точек: {pcd_path}")
    points_3d = read_pcd(pcd_path)
    if len(points_3d) == 0:
        print(f"❌ Облако точек пустое: {pcd_path}")
        return False
    
    print(f"   Точек: {len(points_3d)}")
    
    # Параметры камеры (Fisheye) - точные значения
    # Разрешение: 960 × 540 пикселей
    # Модель: Fisheye (Equidistant)
    fx = 464.650
    fy = 466.252
    cx = 480.834
    cy = 263.607
    
    # Distortion Coefficients (Fisheye): [k1, k2, k3, k4]
    k1 = -0.03780000
    k2 =  0.00205000
    k3 = -0.00642000
    k4 =  0.00363000
    dist_coeffs = np.array([k1, k2, k3, k4], dtype=np.float64)
    
    # Camera Matrix (K)
    camera_matrix = np.array([
        [fx, 0.0, cx],
        [0.0, fy, cy],
        [0.0, 0.0, 1.0]
    ], dtype=np.float64)
    
    print(f"📐 Параметры камеры (Fisheye):")
    print(f"   Разрешение: {image_width} × {image_height}")
    print(f"   fx={fx:.6f}, fy={fy:.6f}, cx={cx:.6f}, cy={cy:.6f}")
    print(f"   Distortion: k1={k1:.8f}, k2={k2:.8f}, k3={k3:.8f}, k4={k4:.8f}")
    
    # Извлекаем R и t из матрицы экстринсики
    R = extrinsic_matrix[:3, :3]
    t = extrinsic_matrix[:3, 3]
    
    print(f"🔗 Матрица экстринсики (Lidar → Camera):")
    print(f"   Translation: [{t[0]:.3f}, {t[1]:.3f}, {t[2]:.3f}] m")
    
    # Преобразуем R в вектор поворота (Rodrigues) для cv2.fisheye.projectPoints
    r_vec, _ = cv2.Rodrigues(R)
    t_vec = t.reshape(3, 1).astype(np.float64)
    
    print(f"   r_vec (Rodrigues): [{r_vec[0,0]:.6f}, {r_vec[1,0]:.6f}, {r_vec[2,0]:.6f}]")
    print(f"   t_vec: [{t_vec[0,0]:.3f}, {t_vec[1,0]:.3f}, {t_vec[2,0]:.3f}]")
    
    # Проецируем точки используя cv2.fisheye.projectPoints
    print("🔍 Проекция точек (cv2.fisheye.projectPoints)...")
    points_2d = project_points_fisheye(
        points_3d,
        camera_matrix,
        dist_coeffs,
        r_vec,
        t_vec
    )
    
    # Преобразуем точки в систему камеры для проверки глубины
    points_camera = (R @ points_3d.T).T + t
    valid_mask = points_camera[:, 2] > 0
    points_3d_valid = points_3d[valid_mask]
    points_2d_valid_prefilter = points_2d[valid_mask]
    
    print(f"   Точек перед камерой (z > 0): {len(points_3d_valid)}")
    
    if len(points_3d_valid) == 0:
        print("❌ Нет точек перед камерой")
        return False
    
    # Фильтруем точки, которые попадают в границы изображения
    valid_2d_mask = (
        (points_2d_valid_prefilter[:, 0] >= 0) & (points_2d_valid_prefilter[:, 0] < image_width) &
        (points_2d_valid_prefilter[:, 1] >= 0) & (points_2d_valid_prefilter[:, 1] < image_height)
    )
    points_2d_valid = points_2d_valid_prefilter[valid_2d_mask]
    points_3d_valid_2d = points_3d_valid[valid_2d_mask]
    points_camera_valid_2d = points_camera[valid_mask][valid_2d_mask]
    
    print(f"   Точек в границах изображения: {len(points_2d_valid)}")
    
    if len(points_2d_valid) == 0:
        print("❌ Нет точек в границах изображения")
        return False
    
    # Создаем визуализацию
    print("🎨 Создание визуализации...")
    vis_image = image.copy()
    
    # Цветовая карта по глубине
    depths = points_camera_valid_2d[:, 2]
    depth_min, depth_max = depths.min(), depths.max()
    depth_range = depth_max - depth_min if depth_max > depth_min else 1.0
    
    # Нормализуем глубину для цветовой карты
    depth_norm = (depths - depth_min) / depth_range
    
    # Применяем цветовую карту (jet colormap)
    for i, (pt_2d, depth) in enumerate(zip(points_2d_valid, depth_norm)):
        x, y = int(pt_2d[0]), int(pt_2d[1])
        
        # Jet colormap: синий -> зеленый -> красный
        if depth < 0.25:
            r, g, b = 0, int(255 * depth * 4), 255
        elif depth < 0.5:
            r, g, b = 0, 255, int(255 * (1 - (depth - 0.25) * 4))
        elif depth < 0.75:
            r, g, b = int(255 * (depth - 0.5) * 4), 255, 0
        else:
            r, g, b = 255, int(255 * (1 - (depth - 0.75) * 4)), 0
        
        # Рисуем точку
        cv2.circle(vis_image, (x, y), 2, (b, g, r), -1)
    
    # Сохраняем результат
    cv2.imwrite(str(output_path), vis_image)
    print(f"✅ Результат сохранен: {output_path}")
    
    return True

def find_image_pcd_pairs(data_dir):
    """Находит пары изображений и PCD файлов"""
    data_path = Path(data_dir)
    pairs = []
    
    # Ищем изображения
    image_exts = ['.jpg', '.jpeg', '.png', '.bmp']
    images = {}
    
    for ext in image_exts:
        for img_path in data_path.rglob(f'*{ext}'):
            # Извлекаем номер кадра из имени файла
            stem = img_path.stem
            # Пробуем найти число в имени файла
            import re
            numbers = re.findall(r'\d+', stem)
            if numbers:
                frame_id = numbers[-1]  # Берем последнее число
                images[frame_id] = img_path
    
    # Ищем PCD файлы
    pcd_files = {}
    for pcd_path in data_path.rglob('*.pcd'):
        stem = pcd_path.stem
        import re
        numbers = re.findall(r'\d+', stem)
        if numbers:
            frame_id = numbers[-1]
            pcd_files[frame_id] = pcd_path
    
    # Создаем пары
    for frame_id in set(images.keys()) & set(pcd_files.keys()):
        pairs.append((frame_id, images[frame_id], pcd_files[frame_id]))
    
    return sorted(pairs, key=lambda x: int(x[0]))

def main():
    parser = argparse.ArgumentParser(
        description='Тестирование оптимизированной матрицы экстринсики на разных кадрах'
    )
    parser.add_argument(
        '--data-dir',
        type=str,
        required=True,
        help='Директория с изображениями и PCD файлами'
    )
    parser.add_argument(
        '--extrinsic-yaml',
        type=str,
        default='optimized_extrinsic_matrix.yaml',
        help='Путь к YAML файлу с оптимизированной матрицей'
    )
    parser.add_argument(
        '--output-dir',
        type=str,
        default='test_optimized_matrix_left/results',
        help='Директория для сохранения результатов'
    )
    parser.add_argument(
        '--max-frames',
        type=int,
        default=None,
        help='Максимальное количество кадров для обработки'
    )
    parser.add_argument(
        '--frames',
        type=str,
        default=None,
        help='Список конкретных кадров через запятую (например: 23,24,25,27,28)'
    )
    
    args = parser.parse_args()
    
    # Загружаем оптимизированную матрицу
    extrinsic_path = Path(args.extrinsic_yaml)
    if not extrinsic_path.is_absolute():
        extrinsic_path = Path(__file__).parent.parent / extrinsic_path
    
    if not extrinsic_path.exists():
        print(f"❌ Файл с матрицей не найден: {extrinsic_path}")
        sys.exit(1)
    
    extrinsic_matrix = load_optimized_extrinsic_matrix(extrinsic_path)
    
    # Находим пары изображений и PCD
    print(f"\n🔍 Поиск пар изображений и PCD в: {args.data_dir}")
    pairs = find_image_pcd_pairs(args.data_dir)
    
    if not pairs:
        print(f"❌ Не найдено пар изображений и PCD в {args.data_dir}")
        sys.exit(1)
    
    print(f"✅ Найдено {len(pairs)} пар")
    
    # Фильтруем по конкретным кадрам, если указаны
    if args.frames:
        frame_list = [int(f.strip()) for f in args.frames.split(',')]
        pairs = [(fid, img, pcd) for fid, img, pcd in pairs if int(fid) in frame_list]
        print(f"   Выбрано {len(pairs)} кадров из списка: {frame_list}")
    
    if args.max_frames:
        pairs = pairs[:args.max_frames]
        print(f"   Обрабатываем первые {len(pairs)} пар")
    
    # Создаем выходную директорию
    output_dir = Path(args.output_dir)
    output_dir.mkdir(parents=True, exist_ok=True)
    
    # Обрабатываем каждую пару
    print(f"\n🚀 Обработка {len(pairs)} кадров...")
    success_count = 0
    
    for frame_id, image_path, pcd_path in pairs:
        print(f"\n{'='*60}")
        print(f"📸 Кадр {frame_id}")
        print(f"{'='*60}")
        
        output_path = output_dir / f"frame_{frame_id}_optimized.jpg"
        
        success = visualize_projection(
            image_path,
            pcd_path,
            output_path,
            extrinsic_matrix
        )
        
        if success:
            success_count += 1
    
    print(f"\n{'='*60}")
    print(f"✅ Обработка завершена: {success_count}/{len(pairs)} успешно")
    print(f"📁 Результаты сохранены в: {output_dir}")
    print(f"{'='*60}")

if __name__ == '__main__':
    main()
