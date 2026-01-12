#!/usr/bin/env python3
"""
Проекция точек PCD на изображение камеры
Использует параметры камеры и матрицу экстринсики для визуализации
"""

import argparse
import sys
import numpy as np
import cv2
from pathlib import Path

try:
    import open3d as o3d
    OPEN3D_AVAILABLE = True
except ImportError:
    OPEN3D_AVAILABLE = False
    try:
        # Альтернатива: чтение PCD вручную
        pass
    except:
        pass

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

def quaternion_to_rotation_matrix(qx, qy, qz, qw):
    """Преобразует quaternion в матрицу поворота"""
    R = np.array([
        [1 - 2*(qy**2 + qz**2), 2*(qx*qy - qz*qw), 2*(qx*qz + qy*qw)],
        [2*(qx*qy + qz*qw), 1 - 2*(qx**2 + qz**2), 2*(qy*qz - qx*qw)],
        [2*(qx*qz - qy*qw), 2*(qy*qz + qx*qw), 1 - 2*(qx**2 + qy**2)]
    ])
    return R

def compose_transform(R, t):
    """Создает матрицу трансформации 4x4 из R и t"""
    T = np.eye(4, dtype=np.float64)
    T[:3, :3] = R
    T[:3, 3] = t
    return T

def load_extrinsic_matrix(matrix_file=None, camera='left'):
    """Загружает матрицу экстринсики из файла или вычисляет из /tf_static"""
    if matrix_file and Path(matrix_file).exists():
        # Загружаем из файла (формат OpenCV YAML)
        fs = cv2.FileStorage(str(matrix_file), cv2.FILE_STORAGE_READ)
        if fs.isOpened():
            extrinsic = fs.getNode("ExtrinsicMat").mat()
            fs.release()
            return extrinsic
        else:
            print(f"⚠️  Не удалось загрузить матрицу из {matrix_file}, вычисляем из /tf_static")
    
    # Вычисляем матрицу экстринсики из /tf_static
    # T_lidar_to_camera = T_base_to_camera * inv(T_base_to_lidar)
    print(f"🔧 Вычисление матрицы экстринсики для {camera} камеры из /tf_static...")
    
    # Трансформации из /tf_static (в радианах)
    if camera == 'left':
        # base_link_ar13 -> leftSideImage
        cam_yaw = np.radians(90.0)   # +90°
        cam_pitch = np.radians(0.0)  # 0°
        cam_roll = np.radians(-90.0) # -90°
        cam_t = np.array([-0.500, -0.400, 1.550])
    elif camera == 'right':
        # base_link_ar13 -> rightSideImage
        cam_yaw = np.radians(-90.0)   # -90°
        cam_pitch = np.radians(0.0)  # 0°
        cam_roll = np.radians(-90.0) # -90°
        cam_t = np.array([0.500, -0.400, 1.550])
    else:  # front
        # base_link_ar13 -> frontImage
        cam_yaw = np.radians(0.0)    # 0°
        cam_pitch = np.radians(0.0)  # 0°
        cam_roll = np.radians(-95.73) # -95.73°
        cam_t = np.array([-0.200, 0.601, 1.323])
    
    # base_link_ar13 -> minsEth_livox (лидар)
    lidar_yaw = np.radians(89.99)   # +89.99°
    lidar_pitch = np.radians(33.98) # +33.98°
    lidar_roll = np.radians(0.0)    # 0°
    lidar_t = np.array([0.000, 0.620, 1.750])
    
    # Создаем матрицы трансформации
    R_cam = euler_to_rotation_matrix(cam_yaw, cam_pitch, cam_roll)
    T_base_to_cam = compose_transform(R_cam, cam_t)
    
    R_lidar = euler_to_rotation_matrix(lidar_yaw, lidar_pitch, lidar_roll)
    T_base_to_lidar = compose_transform(R_lidar, lidar_t)
    
    # Вычисляем T_lidar_to_camera = T_base_to_camera * inv(T_base_to_lidar)
    T_lidar_to_base = np.linalg.inv(T_base_to_lidar)
    T_lidar_to_cam = T_base_to_cam @ T_lidar_to_base
    
    print(f"✅ Матрица экстринсики вычислена")
    print(f"   Translation: [{T_lidar_to_cam[0,3]:.3f}, {T_lidar_to_cam[1,3]:.3f}, {T_lidar_to_cam[2,3]:.3f}]")
    
    return T_lidar_to_cam

def project_points_fisheye(points_3d, camera_matrix, dist_coeffs, r_vec, t_vec):
    """Проецирует 3D точки на 2D плоскость используя fisheye модель"""
    # Преобразуем точки в формат OpenCV
    points_cv = points_3d.reshape(-1, 1, 3).astype(np.float64)
    
    # Проецируем точки
    points_2d = cv2.fisheye.projectPoints(
        points_cv,
        r_vec,
        t_vec,
        camera_matrix,
        dist_coeffs
    )[0]
    
    return points_2d.reshape(-1, 2)

def visualize_projection(image_path, pcd_path, output_path=None, 
                        extrinsic_matrix=None, camera_params=None):
    """Визуализирует проекцию точек PCD на изображение"""
    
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
    print(f"   Диапазон координат:")
    print(f"      X: [{points_3d[:, 0].min():.2f}, {points_3d[:, 0].max():.2f}]")
    print(f"      Y: [{points_3d[:, 1].min():.2f}, {points_3d[:, 1].max():.2f}]")
    print(f"      Z: [{points_3d[:, 2].min():.2f}, {points_3d[:, 2].max():.2f}]")
    
    # Параметры камеры (Left камера из MCAP)
    if camera_params is None:
        # Параметры left камеры из MCAP
        fx = 464.650
        fy = 466.252
        cx = 480.834
        cy = 263.607
        dist_coeffs = np.array([-0.0378, 0.00205, -0.00642, 0.00363], dtype=np.float64)
    else:
        fx, fy, cx, cy = camera_params['fx'], camera_params['fy'], camera_params['cx'], camera_params['cy']
        dist_coeffs = np.array(camera_params['dist_coeffs'], dtype=np.float64)
    
    camera_matrix = np.array([
        [fx, 0, cx],
        [0, fy, cy],
        [0, 0, 1]
    ], dtype=np.float64)
    
    print(f"📐 Параметры камеры:")
    print(f"   fx={fx:.3f}, fy={fy:.3f}, cx={cx:.3f}, cy={cy:.3f}")
    print(f"   Коэффициенты дисторсии: {dist_coeffs}")
    
    # Матрица экстринсики
    if extrinsic_matrix is None:
        extrinsic_matrix = load_extrinsic_matrix()
    
    print(f"🔗 Матрица экстринсики:")
    print(extrinsic_matrix)
    
    # Извлекаем R и t из матрицы экстринсики
    R = extrinsic_matrix[:3, :3]
    t = extrinsic_matrix[:3, 3]
    
    # Преобразуем R в вектор поворота (Rodrigues)
    r_vec, _ = cv2.Rodrigues(R)
    t_vec = t.reshape(3, 1).astype(np.float64)
    
    # ВАЖНО: для cv2.fisheye.projectPoints нужно передавать точки в системе ЛИДАРА
    # (не в системе камеры), и правильные r_vec и t_vec из матрицы экстринсики
    # Функция сама выполнит преобразование: P_camera = R * P_lidar + t
    
    # Фильтруем точки, которые находятся перед камерой (проверяем после проекции)
    # Но сначала проецируем все точки
    print("🔍 Проекция точек (fisheye модель)...")
    points_2d = project_points_fisheye(
        points_3d,  # Точки в системе лидара!
        camera_matrix,
        dist_coeffs,
        r_vec,
        t_vec  # Правильный вектор трансляции из матрицы экстринсики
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
    
    # Дополнительная проверка: анализируем распределение точек
    if len(points_2d_valid) > 0:
        x_coords = points_2d_valid[:, 0]
        y_coords = points_2d_valid[:, 1]
        print(f"   Распределение точек по X: [{x_coords.min():.1f}, {x_coords.max():.1f}]")
        print(f"   Распределение точек по Y: [{y_coords.min():.1f}, {y_coords.max():.1f}]")
        print(f"   Центр масс: ({x_coords.mean():.1f}, {y_coords.mean():.1f})")
    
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
            # Синий -> Голубой
            r = 0
            g = int(255 * depth * 4)
            b = 255
        elif depth < 0.5:
            # Голубой -> Зеленый
            r = 0
            g = 255
            b = int(255 * (1 - (depth - 0.25) * 4))
        elif depth < 0.75:
            # Зеленый -> Желтый
            r = int(255 * (depth - 0.5) * 4)
            g = 255
            b = 0
        else:
            # Желтый -> Красный
            r = 255
            g = int(255 * (1 - (depth - 0.75) * 4))
            b = 0
        
        # Рисуем точку
        cv2.circle(vis_image, (x, y), 2, (b, g, r), -1)
    
    # Сохраняем результат
    if output_path is None:
        output_path = Path(image_path).parent / f"{Path(image_path).stem}_projected.jpg"
    else:
        output_path = Path(output_path)
    
    cv2.imwrite(str(output_path), vis_image)
    print(f"✅ Результат сохранен: {output_path}")
    
    # Статистика
    print()
    print("📊 Статистика:")
    print(f"   Всего точек в PCD: {len(points_3d)}")
    print(f"   Точек перед камерой: {len(points_3d_valid)}")
    print(f"   Точек в границах изображения: {len(points_2d_valid)}")
    print(f"   Диапазон глубины: {depth_min:.2f} - {depth_max:.2f} м")
    
    return True

def main():
    parser = argparse.ArgumentParser(
        description='Проекция точек PCD на изображение камеры'
    )
    parser.add_argument(
        '--image',
        type=str,
        required=True,
        help='Путь к изображению'
    )
    parser.add_argument(
        '--pcd',
        type=str,
        required=True,
        help='Путь к PCD файлу'
    )
    parser.add_argument(
        '--output',
        type=str,
        default=None,
        help='Путь для сохранения результата (по умолчанию: image_projected.jpg)'
    )
    parser.add_argument(
        '--extrinsic',
        type=str,
        default=None,
        help='Путь к файлу с матрицей экстринсики (YAML формат OpenCV)'
    )
    parser.add_argument(
        '--camera',
        type=str,
        default='left',
        choices=['left', 'right', 'front'],
        help='Какая камера используется (по умолчанию: left)'
    )
    
    args = parser.parse_args()
    
    # Загружаем матрицу экстринсики, если указана, иначе вычисляем из /tf_static
    extrinsic_matrix = load_extrinsic_matrix(args.extrinsic, args.camera)
    
    success = visualize_projection(
        args.image,
        args.pcd,
        args.output,
        extrinsic_matrix
    )
    
    sys.exit(0 if success else 1)

if __name__ == '__main__':
    main()

