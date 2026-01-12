#!/usr/bin/env python3
"""
Выводит матрицу экстринсики для дефолтной fisheye проекции
"""

import sys
import numpy as np
from project_pcd_on_image import load_extrinsic_matrix

def main():
    camera = 'left'
    
    print("=" * 70)
    print("Матрица экстринсики для дефолтной fisheye проекции")
    print("=" * 70)
    print(f"Камера: {camera}")
    print(f"Источник: /tf_static (без модификаций)")
    print(f"Проекция: fisheye (equidistant)")
    print()
    
    # Загружаем дефолтную матрицу
    extrinsic_matrix = load_extrinsic_matrix(None, camera)
    
    print("Матрица экстринсики (4x4):")
    print("-" * 70)
    print(extrinsic_matrix)
    print()
    
    # Извлекаем компоненты
    R = extrinsic_matrix[:3, :3]
    t = extrinsic_matrix[:3, 3]
    
    print("Компоненты матрицы:")
    print("-" * 70)
    print("Матрица поворота R (3x3):")
    print(R)
    print()
    print("Вектор трансляции t (3x1):")
    print(t)
    print()
    
    # Вычисляем углы Эйлера из матрицы поворота
    # Используем ZYX порядок
    sy = -R[2, 0]  # sin(pitch)
    cy = np.sqrt(R[0, 0]**2 + R[1, 0]**2)  # cos(pitch)
    
    if cy > 1e-6:
        yaw = np.arctan2(R[1, 0], R[0, 0])
        pitch = np.arctan2(-R[2, 0], cy)
        roll = np.arctan2(R[2, 1], R[2, 2])
    else:
        # Gimbal lock
        yaw = np.arctan2(-R[0, 1], R[1, 1])
        pitch = np.arctan2(-R[2, 0], cy)
        roll = 0
    
    print("Углы Эйлера (ZYX порядок):")
    print(f"  Yaw (Z):   {np.degrees(yaw):8.3f}°  ({yaw:10.6f} рад)")
    print(f"  Pitch (Y): {np.degrees(pitch):8.3f}°  ({pitch:10.6f} рад)")
    print(f"  Roll (X):  {np.degrees(roll):8.3f}°  ({roll:10.6f} рад)")
    print()
    
    print("Трансляция:")
    print(f"  X: {t[0]:10.6f} м")
    print(f"  Y: {t[1]:10.6f} м")
    print(f"  Z: {t[2]:10.6f} м")
    print()
    
    # Форматированный вывод для копирования
    print("=" * 70)
    print("Форматированный вывод (для копирования):")
    print("=" * 70)
    print("Матрица экстринсики:")
    print("[")
    for i in range(4):
        row = "  ["
        for j in range(4):
            row += f"{extrinsic_matrix[i, j]:15.8e}"
            if j < 3:
                row += ", "
        row += "]"
        if i < 3:
            row += ","
        print(row)
    print("]")
    print()
    
    print("NumPy формат:")
    print("extrinsic_matrix = np.array([")
    for i in range(4):
        row = "    ["
        for j in range(4):
            row += f"{extrinsic_matrix[i, j]:15.8e}"
            if j < 3:
                row += ", "
        row += "]"
        if i < 3:
            row += ","
        print(row)
    print("])")
    print()
    
    return 0

if __name__ == '__main__':
    sys.exit(main())

