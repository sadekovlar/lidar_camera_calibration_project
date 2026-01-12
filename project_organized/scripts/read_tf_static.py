#!/usr/bin/env python3
"""
Чтение трансформаций из /tf_static в MCAP файле
Извлекает углы отклонения лидара (yaw, pitch, roll) и translation
"""

import argparse
import sys
from pathlib import Path
import math

try:
    from rosbags.rosbag2 import Reader
    from rosbags.typesys.stores import Stores
    from rosbags.typesys import get_typestore
    ROSBAGS_AVAILABLE = True
except ImportError:
    ROSBAGS_AVAILABLE = False
    try:
        from mcap.reader import make_reader
        from mcap_ros2.reader import read_ros2_messages
        MCAP_AVAILABLE = True
    except ImportError:
        MCAP_AVAILABLE = False
        print("❌ Необходимые библиотеки не установлены.")
        print("   Установите: pip install rosbags ИЛИ pip install mcap mcap-ros2-support")
        sys.exit(1)

def quaternion_to_euler(qx, qy, qz, qw):
    """Преобразует quaternion в углы Эйлера (yaw, pitch, roll) в радианах."""
    # Roll (x-axis rotation)
    sinr_cosp = 2 * (qw * qx + qy * qz)
    cosr_cosp = 1 - 2 * (qx * qx + qy * qy)
    roll = math.atan2(sinr_cosp, cosr_cosp)
    
    # Pitch (y-axis rotation)
    sinp = 2 * (qw * qy - qz * qx)
    if abs(sinp) >= 1:
        pitch = math.copysign(math.pi / 2, sinp)  # use 90 degrees if out of range
    else:
        pitch = math.asin(sinp)
    
    # Yaw (z-axis rotation)
    siny_cosp = 2 * (qw * qz + qx * qy)
    cosy_cosp = 1 - 2 * (qy * qy + qz * qz)
    yaw = math.atan2(siny_cosp, cosy_cosp)
    
    return yaw, pitch, roll

def read_tf_static(mcap_file):
    """Читает трансформации из /tf_static в MCAP файле."""
    
    if not Path(mcap_file).exists():
        print(f"❌ Файл не найден: {mcap_file}")
        return None
    
    print(f"📂 Чтение MCAP файла: {mcap_file}")
    print("")
    
    transforms = []
    
    if ROSBAGS_AVAILABLE:
        # Используем rosbags
        reader = Reader(Path(mcap_file))
        reader.open()
        
        # Получаем typestore для ROS 2
        typestore = get_typestore(Stores.ROS2_HUMBLE)
        
        # Ищем топик /tf_static
        tf_static_topic = None
        for connection in reader.connections:
            if connection.topic == '/tf_static':
                tf_static_topic = connection
                break
        
        if tf_static_topic is None:
            print("❌ Топик /tf_static не найден в MCAP файле")
            print("")
            print("📋 Доступные топики:")
            for connection in reader.connections:
                print(f"   - {connection.topic} ({connection.msgtype})")
            reader.close()
            return None
        
        print(f"✅ Найден топик /tf_static")
        print(f"   Тип сообщения: {tf_static_topic.msgtype}")
        print("")
        
        # Читаем сообщения
        for connection, timestamp, rawdata in reader.messages([tf_static_topic]):
            try:
                # Десериализуем сообщение
                msg = typestore.deserialize_cdr(rawdata, connection.msgtype)
                
                # tf2_msgs/msg/TFMessage содержит массив transforms
                if hasattr(msg, 'transforms'):
                    for transform_stamped in msg.transforms:
                        # TransformStamped содержит:
                        # - header (с frame_id)
                        # - child_frame_id
                        # - transform (translation и rotation)
                        
                        parent_frame = transform_stamped.header.frame_id
                        child_frame = transform_stamped.child_frame_id
                        
                        # Translation
                        tx = transform_stamped.transform.translation.x
                        ty = transform_stamped.transform.translation.y
                        tz = transform_stamped.transform.translation.z
                        
                        # Rotation (quaternion)
                        qx = transform_stamped.transform.rotation.x
                        qy = transform_stamped.transform.rotation.y
                        qz = transform_stamped.transform.rotation.z
                        qw = transform_stamped.transform.rotation.w
                        
                        # Преобразуем quaternion в углы Эйлера
                        yaw, pitch, roll = quaternion_to_euler(qx, qy, qz, qw)
                        
                        transforms.append({
                            'parent_frame': parent_frame,
                            'child_frame': child_frame,
                            'translation': (tx, ty, tz),
                            'rotation_quat': (qx, qy, qz, qw),
                            'rotation_euler': (yaw, pitch, roll),
                            'timestamp': timestamp
                        })
            except Exception as e:
                print(f"⚠️  Ошибка при чтении сообщения: {e}")
                continue
        
        reader.close()
    
    elif MCAP_AVAILABLE:
        # Используем mcap напрямую
        with open(mcap_file, 'rb') as f:
            reader = make_reader(f)
            
            # Читаем сообщения через mcap_ros2
            try:
                print("✅ Используем mcap_ros2 для чтения /tf_static")
                print("")
                
                for topic, message, timestamp in read_ros2_messages(reader, topics=['/tf_static']):
                    try:
                        # message - это tf2_msgs/msg/TFMessage
                        if hasattr(message, 'transforms'):
                            for transform_stamped in message.transforms:
                                parent_frame = transform_stamped.header.frame_id
                                child_frame = transform_stamped.child_frame_id
                                
                                # Translation
                                tx = transform_stamped.transform.translation.x
                                ty = transform_stamped.transform.translation.y
                                tz = transform_stamped.transform.translation.z
                                
                                # Rotation (quaternion)
                                qx = transform_stamped.transform.rotation.x
                                qy = transform_stamped.transform.rotation.y
                                qz = transform_stamped.transform.rotation.z
                                qw = transform_stamped.transform.rotation.w
                                
                                # Преобразуем quaternion в углы Эйлера
                                yaw, pitch, roll = quaternion_to_euler(qx, qy, qz, qw)
                                
                                transforms.append({
                                    'parent_frame': parent_frame,
                                    'child_frame': child_frame,
                                    'translation': (tx, ty, tz),
                                    'rotation_quat': (qx, qy, qz, qw),
                                    'rotation_euler': (yaw, pitch, roll),
                                    'timestamp': timestamp
                                })
                    except Exception as e:
                        print(f"⚠️  Ошибка при обработке сообщения: {e}")
                        import traceback
                        traceback.print_exc()
                        continue
            except Exception as e:
                print(f"⚠️  Ошибка при чтении через mcap_ros2: {e}")
                import traceback
                traceback.print_exc()
                print("   Попробуйте использовать rosbags")
                return None
    
    return transforms

def main():
    parser = argparse.ArgumentParser(description='Чтение трансформаций из /tf_static в MCAP файле')
    parser.add_argument('--mcap', type=str, required=True, help='Путь к MCAP файлу')
    parser.add_argument('--filter', type=str, default='livox', help='Фильтр по имени фрейма (по умолчанию: livox)')
    
    args = parser.parse_args()
    
    transforms = read_tf_static(args.mcap)
    
    if transforms is None:
        return
    
    if len(transforms) == 0:
        print("❌ Трансформации не найдены")
        return
    
    print(f"📊 Найдено {len(transforms)} трансформаций:")
    print("")
    
    # Фильтруем по имени фрейма (livox, lidar и т.д.)
    lidar_transforms = []
    for tf in transforms:
        if args.filter.lower() in tf['child_frame'].lower() or args.filter.lower() in tf['parent_frame'].lower():
            lidar_transforms.append(tf)
    
    if len(lidar_transforms) == 0:
        print(f"⚠️  Трансформации с '{args.filter}' не найдены")
        print("")
        print("📋 Все найденные трансформации:")
        for tf in transforms:
            print(f"   {tf['parent_frame']} -> {tf['child_frame']}")
        return
    
    print(f"🎯 Трансформации, связанные с '{args.filter}':")
    print("")
    
    for tf in lidar_transforms:
        yaw, pitch, roll = tf['rotation_euler']
        tx, ty, tz = tf['translation']
        
        print(f"📐 {tf['parent_frame']} -> {tf['child_frame']}")
        print(f"   Translation: x={tx:+.4f} m, y={ty:+.4f} m, z={tz:+.4f} m")
        print(f"   Rotation (Euler):")
        print(f"      Yaw (Z):   {math.degrees(yaw):+7.2f}° ({yaw:+.4f} rad)")
        print(f"      Pitch (Y): {math.degrees(pitch):+7.2f}° ({pitch:+.4f} rad)")
        print(f"      Roll (X):  {math.degrees(roll):+7.2f}° ({roll:+.4f} rad)")
        print(f"   Rotation (Quaternion): w={tf['rotation_quat'][3]:+.4f}, x={tf['rotation_quat'][0]:+.4f}, y={tf['rotation_quat'][1]:+.4f}, z={tf['rotation_quat'][2]:+.4f}")
        print("")
    
    # Выводим рекомендуемые параметры для калибровки
    if len(lidar_transforms) > 0:
        tf = lidar_transforms[0]  # Берем первую трансформацию
        yaw, pitch, roll = tf['rotation_euler']
        tx, ty, tz = tf['translation']
        
        print("💡 Рекомендуемые начальные параметры для калибровки:")
        print("")
        print(f"   Yaw:   {yaw:+.4f} rad ({math.degrees(yaw):+.2f}°)")
        print(f"   Pitch: {pitch:+.4f} rad ({math.degrees(pitch):+.2f}°)")
        print(f"   Roll:  {roll:+.4f} rad ({math.degrees(roll):+.2f}°)")
        print(f"   Tx:    {tx:+.4f} m")
        print(f"   Ty:    {ty:+.4f} m")
        print(f"   Tz:    {tz:+.4f} m")
        print("")
        print("📝 Матрица экстринсики (4x4):")
        print("")
        
        # Создаем матрицу поворота из yaw, pitch, roll
        cos_yaw = math.cos(yaw)
        sin_yaw = math.sin(yaw)
        cos_pitch = math.cos(pitch)
        sin_pitch = math.sin(pitch)
        cos_roll = math.cos(roll)
        sin_roll = math.sin(roll)
        
        # Матрица поворота (ZYX порядок)
        R = [
            [cos_yaw * cos_pitch, cos_yaw * sin_pitch * sin_roll - sin_yaw * cos_roll, cos_yaw * sin_pitch * cos_roll + sin_yaw * sin_roll],
            [sin_yaw * cos_pitch, sin_yaw * sin_pitch * sin_roll + cos_yaw * cos_roll, sin_yaw * sin_pitch * cos_roll - cos_yaw * sin_roll],
            [-sin_pitch, cos_pitch * sin_roll, cos_pitch * cos_roll]
        ]
        
        # Матрица 4x4
        print(f"   [{R[0][0]:+.6f}, {R[0][1]:+.6f}, {R[0][2]:+.6f}, {tx:+.6f},")
        print(f"    {R[1][0]:+.6f}, {R[1][1]:+.6f}, {R[1][2]:+.6f}, {ty:+.6f},")
        print(f"    {R[2][0]:+.6f}, {R[2][1]:+.6f}, {R[2][2]:+.6f}, {tz:+.6f},")
        print(f"    0.0,           0.0,           0.0,           1.0]")
        print("")
        
        # Для YAML конфига
        print("📄 Для config_indoor.yaml:")
        print("")
        matrix_data = [
            R[0][0], R[0][1], R[0][2], tx,
            R[1][0], R[1][1], R[1][2], ty,
            R[2][0], R[2][1], R[2][2], tz,
            0.0, 0.0, 0.0, 1.0
        ]
        matrix_str = ", ".join([f"{x:.6f}" for x in matrix_data])
        print(f"   data: [{matrix_str}]")

if __name__ == "__main__":
    main()

