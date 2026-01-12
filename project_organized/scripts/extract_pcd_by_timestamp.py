#!/usr/bin/env python3
"""
Извлечение облака точек по timestamp из MCAP файла и конвертация в PCD
"""

import sys
from pathlib import Path
from mcap.reader import make_reader
import numpy as np

try:
    from mcap_ros2.reader import read_ros2_messages
    from sensor_msgs.msg import PointCloud2
    from sensor_msgs_py import point_cloud2
    ROS2_AVAILABLE = True
except ImportError:
    ROS2_AVAILABLE = False
    print("⚠️  ROS 2 библиотеки не доступны, будет использован упрощенный метод")

def extract_pointcloud_by_timestamp(mcap_file, target_timestamp_sec, output_pcd, tolerance_sec=0.1):
    """
    Извлекает облако точек по timestamp и сохраняет в PCD
    
    Args:
        mcap_file: путь к MCAP файлу
        target_timestamp_sec: целевой timestamp в секундах (например, 1763604541.213396053)
        output_pcd: путь к выходному PCD файлу
        tolerance_sec: допустимое отклонение timestamp (по умолчанию 0.1 сек)
    """
    print(f"📖 Чтение MCAP файла: {mcap_file}")
    print(f"🎯 Целевой timestamp: {target_timestamp_sec} сек")
    print(f"📝 Выходной файл: {output_pcd}")
    print()
    
    target_timestamp_ns = int(target_timestamp_sec * 1_000_000_000)
    tolerance_ns = int(tolerance_sec * 1_000_000_000)
    
    found = False
    best_match = None
    best_diff = float('inf')
    
    try:
        with open(mcap_file, 'rb') as f:
            reader = make_reader(f)
            
            print("🔍 Поиск облака точек...")
            message_count = 0
            
            for schema, channel, message in reader.iter_messages():
                message_count += 1
                
                # Проверяем, что это PointCloud2
                if schema.name != 'sensor_msgs/msg/PointCloud2':
                    continue
                
                # Получаем timestamp из сообщения
                timestamp_ns = message.log_time
                timestamp_sec = timestamp_ns / 1_000_000_000
                
                # Вычисляем разницу
                diff_ns = abs(timestamp_ns - target_timestamp_ns)
                diff_sec = diff_ns / 1_000_000_000
                
                if diff_sec < best_diff:
                    best_diff = diff_sec
                    best_match = (schema, channel, message, timestamp_sec)
                
                # Если нашли точное соUntitledвпадение в пределах tolerance
                if diff_ns <= tolerance_ns:
                    found = True
                    best_match = (schema, channel, message, timestamp_sec)
                    print(f"✅ Найдено точное совпадение!")
                    print(f"   Timestamp: {timestamp_sec} сек")
                    print(f"   Разница: {diff_sec:.6f} сек")
                    break
                
                if message_count % 10000 == 0:
                    print(f"   Проверено сообщений: {message_count:,}")
            
            if not found and best_match:
                print(f"⚠️  Точное совпадение не найдено, используем ближайшее:")
                print(f"   Timestamp: {best_match[3]} сек")
                print(f"   Разница: {best_diff:.6f} сек")
                found = True
            
            if not found:
                print(f"❌ Облако точек не найдено для timestamp {target_timestamp_sec}")
                return False
            
            # Декодируем сообщение
            print()
            print("📦 Декодирование облака точек...")
            
            if not ROS2_AVAILABLE:
                print("❌ ROS 2 библиотеки не доступны")
                print("   Установите: pip install mcap-ros2-support")
                print("   Или используйте Docker с ROS 2")
                return False
            
            pointcloud_msg = None
            target_time = best_match[2].log_time
            
            # Перечитываем файл для декодирования
            with open(mcap_file, 'rb') as f2:
                reader2 = make_reader(f2)
                try:
                    for decoded_msg in read_ros2_messages(reader2, topics=[best_match[1].topic]):
                        if isinstance(decoded_msg, tuple) and len(decoded_msg) >= 3:
                            schema2, channel2, msg2 = decoded_msg[:3]
                            if hasattr(msg2, 'log_time') and abs(msg2.log_time - target_time) < 1000000:  # 1ms tolerance
                                pointcloud_msg = msg2
                                break
                        elif hasattr(decoded_msg, 'log_time') and abs(decoded_msg.log_time - target_time) < 1000000:
                            pointcloud_msg = decoded_msg
                            break
                except Exception as e:
                    print(f"   ⚠️  Ошибка при декодировании: {e}")
                    import traceback
                    traceback.print_exc()
            
            if pointcloud_msg is None:
                print("❌ Не удалось декодировать сообщение")
                return False
            
            # Конвертируем в PCD
            print("💾 Сохранение в PCD формат...")
            save_pointcloud_to_pcd(pointcloud_msg, output_pcd)
            
            print()
            print("✅ Облако точек успешно извлечено!")
            print(f"   Файл: {output_pcd}")
            
            return True
            
    except Exception as e:
        print(f"❌ Ошибка: {e}")
        import traceback
        traceback.print_exc()
        return False


def save_pointcloud_to_pcd(msg, output_path):
    """Сохраняет PointCloud2 сообщение в PCD формат"""
    
    # Читаем точки
    field_names = [field.name for field in msg.fields]
    print(f"   Поля: {field_names}")
    
    # Определяем доступные поля
    requested_fields = ["x", "y", "z"]
    if "intensity" in field_names or "i" in field_names:
        requested_fields.append("intensity" if "intensity" in field_names else "i")
    
    try:
        points = list(point_cloud2.read_points(
            msg,
            field_names=tuple(requested_fields),
            skip_nans=True
        ))
    except Exception as e:
        print(f"   ⚠️  Ошибка чтения точек: {e}")
        return False
    
    print(f"   Количество точек: {len(points)}")
    
    # Записываем PCD файл
    has_intensity = len(requested_fields) > 3
    
    with open(output_path, 'w') as f:
        f.write("# .PCD v0.7 - Point Cloud Data file format\n")
        f.write("VERSION 0.7\n")
        if has_intensity:
            f.write("FIELDS x y z intensity\n")
            f.write("SIZE 4 4 4 4\n")
            f.write("TYPE F F F F\n")
            f.write("COUNT 1 1 1 1\n")
        else:
            f.write("FIELDS x y z\n")
            f.write("SIZE 4 4 4\n")
            f.write("TYPE F F F\n")
            f.write("COUNT 1 1 1\n")
        f.write(f"WIDTH {len(points)}\n")
        f.write("HEIGHT 1\n")
        f.write("VIEWPOINT 0 0 0 1 0 0 0\n")
        f.write(f"POINTS {len(points)}\n")
        f.write("DATA ascii\n")
        
        points_written = 0
        for point in points:
            try:
                if hasattr(point, 'x') and hasattr(point, 'y') and hasattr(point, 'z'):
                    x, y, z = float(point.x), float(point.y), float(point.z)
                    intensity = float(getattr(point, 'intensity', 0.0)) if has_intensity else 0.0
                elif hasattr(point, '__getitem__'):
                    x, y, z = float(point[0]), float(point[1]), float(point[2])
                    intensity = float(point[3]) if has_intensity and len(point) > 3 else 0.0
                else:
                    continue
                
                import math
                if math.isnan(x) or math.isnan(y) or math.isnan(z):
                    continue
                
                if has_intensity:
                    f.write(f"{x} {y} {z} {intensity}\n")
                else:
                    f.write(f"{x} {y} {z}\n")
                points_written += 1
            except Exception as e:
                continue
        
        print(f"   Записано точек: {points_written}")


def main():
    if len(sys.argv) < 3:
        print("Использование: python3 extract_pcd_by_timestamp.py <mcap_file> <timestamp_sec> [output.pcd]")
        print("Пример: python3 extract_pcd_by_timestamp.py file.mcap 1763604541.213396053 output.pcd")
        sys.exit(1)
    
    mcap_file = Path(sys.argv[1])
    timestamp_sec = float(sys.argv[2])
    
    if len(sys.argv) >= 4:
        output_pcd = Path(sys.argv[3])
    else:
        output_pcd = Path(f"pointcloud_{timestamp_sec:.6f}.pcd")
    
    if not mcap_file.exists():
        print(f"❌ Файл не найден: {mcap_file}")
        sys.exit(1)
    
    success = extract_pointcloud_by_timestamp(mcap_file, timestamp_sec, output_pcd)
    sys.exit(0 if success else 1)


if __name__ == '__main__':
    main()

