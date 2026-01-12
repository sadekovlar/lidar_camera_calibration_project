#!/bin/bash
# Калибровка всех камер (front, left, right) с одинаковыми параметрами fisheye

set +e

SCRIPT_DIR="$(cd "$(dirname "${BASH_SOURCE[0]}")" && pwd)"
SYNCED_DIR="${1:-data/right_camera_time_range}"
OUTPUT_BASE_DIR="${2:-data/multi_scene_all}"

echo "═══════════════════════════════════════════════════════════════"
echo "КАЛИБРОВКА ВСЕХ КАМЕР (FRONT, LEFT, RIGHT)"
echo "═══════════════════════════════════════════════════════════════"
echo ""
echo "📂 Директория с синхронизированными парами: $SYNCED_DIR"
echo "📁 Базовая директория для результатов: $OUTPUT_BASE_DIR"
echo ""

# Проверяем наличие директорий
LIDAR_DIR="$SYNCED_DIR/lidar"
CAM_FRONT_DIR="$SYNCED_DIR/cam_front"
CAM_LEFT_DIR="$SYNCED_DIR/cam_left"
CAM_RIGHT_DIR="$SYNCED_DIR/cam_right"

if [ ! -d "$LIDAR_DIR" ]; then
    echo "❌ Директория с облаками точек не найдена: $LIDAR_DIR"
    exit 1
fi

# Проверяем наличие камер
CAMERAS=()
if [ -d "$CAM_FRONT_DIR" ] && [ "$(ls -A $CAM_FRONT_DIR/*.jpg 2>/dev/null)" ]; then
    CAMERAS+=("front")
    echo "✅ Front камера найдена"
fi
if [ -d "$CAM_LEFT_DIR" ] && [ "$(ls -A $CAM_LEFT_DIR/*.jpg 2>/dev/null)" ]; then
    CAMERAS+=("left")
    echo "✅ Left камера найдена"
fi
if [ -d "$CAM_RIGHT_DIR" ] && [ "$(ls -A $CAM_RIGHT_DIR/*.jpg 2>/dev/null)" ]; then
    CAMERAS+=("right")
    echo "✅ Right камера найдена"
fi

if [ ${#CAMERAS[@]} -eq 0 ]; then
    echo "❌ Не найдено ни одной камеры!"
    exit 1
fi

echo ""
echo "📷 Найдено камер: ${#CAMERAS[@]} (${CAMERAS[*]})"
echo ""

# Параметры fisheye камеры (одинаковые для всех)
FX=464.650
FY=466.252
CX=480.834
CY=263.607
# Коэффициенты дисторсии fisheye (k1, k2, k3, k4)
K1=-0.0378
K2=0.00205
K3=-0.00642
K4=0.00363
WIDTH=960
HEIGHT=540

# Матрицы экстринсики из /tf_static для каждой камеры
# Вычислены как T_lidar_to_camera = T_base_to_camera * inv(T_base_to_lidar)
# Формат: [R11, R12, R13, Tx, R21, R22, R23, Ty, R31, R32, R33, Tz, 0, 0, 0, 1]

# Функция для получения матрицы T_lidar_to_camera из /tf_static
compute_lidar_to_camera() {
    local camera_name=$1
    
    case $camera_name in
        "front")
            # Front camera: base_link_ar13 -> frontImage
            # Yaw: 0°, Pitch: 0°, Roll: -95.73°, Translation: x=-0.200, y=0.601, z=1.323
            # LiDAR: base_link_ar13 -> minsEth_livox
            # Yaw: +89.99°, Pitch: +33.98°, Roll: 0°, Translation: x=0, y=0.62, z=1.75
            # T_lidar_to_front вычислена из этих трансформаций
            echo "0.000145, 0.829233, -0.558903, 0.463957, -1.000000, 0.000175, 0.000000, -0.000108, 0.000098, 0.558903, 0.829233, -1.797677, 0.000000, 0.000000, 0.000000, 1.000000"
            ;;
        "left")
            # Left camera: base_link_ar13 -> leftSideImage
            # Yaw: +90°, Pitch: 0°, Roll: -90°, Translation: x=-0.500, y=-0.400, z=1.550
            # T_lidar_to_left вычислена из этих трансформаций
            echo "-0.000098, -0.558903, -0.829233, 1.297677, 0.000145, 0.829233, -0.558903, 0.063957, 1.000000, -0.000175, 0.000000, 1.550108, 0.000000, 0.000000, 0.000000, 1.000000"
            ;;
        "right")
            # Right camera: base_link_ar13 -> rightSideImage
            # Yaw: -90°, Pitch: 0°, Roll: -90°, Translation: x=0.500, y=-0.400, z=1.550
            # T_lidar_to_right вычислена из этих трансформаций
            echo "0.000098, 0.558903, 0.829233, -1.297677, -0.000145, -0.829233, 0.558903, -0.863957, 1.000000, -0.000175, 0.000000, 1.550108, 0.000000, 0.000000, 0.000000, 1.000000"
            ;;
        *)
            echo "0.000145, 0.829233, -0.558903, 0.463957, -1.000000, 0.000175, 0.000000, -0.000108, 0.000098, 0.558903, 0.829233, -1.797677, 0.000000, 0.000000, 0.000000, 1.000000"
            ;;
    esac
}

# Обрабатываем каждую камеру
for CAMERA in "${CAMERAS[@]}"; do
    echo ""
    echo "═══════════════════════════════════════════════════════════════"
    echo "ОБРАБОТКА КАМЕРЫ: $CAMERA"
    echo "═══════════════════════════════════════════════════════════════"
    echo ""
    
    CAM_DIR="$SYNCED_DIR/cam_$CAMERA"
    OUTPUT_DIR="$OUTPUT_BASE_DIR/${CAMERA}"
    IMAGE_DIR="$OUTPUT_DIR/image"
    PCD_DIR="$OUTPUT_DIR/pcd"
    RESULT_DIR="results_multi_scene_${CAMERA}"
    
    mkdir -p "$IMAGE_DIR" "$PCD_DIR" "$RESULT_DIR"
    
    # Находим все PCD файлы и сортируем по имени (timestamp)
    PCD_FILES=($(ls "$LIDAR_DIR"/*.pcd 2>/dev/null | sort))
    NUM_SCENES=${#PCD_FILES[@]}
    
    if [ $NUM_SCENES -eq 0 ]; then
        echo "❌ Облака точек не найдены в $LIDAR_DIR"
        continue
    fi
    
    echo "📊 Найдено PCD файлов: $NUM_SCENES"
    echo ""
    
    # Копируем файлы с правильными именами
    COPIED=0
    FILE_INDEX=0
    for pcd_file in "${PCD_FILES[@]}"; do
        base_name=$(basename "$pcd_file" .pcd)
        
        # Находим соответствующее изображение
        img_file="$CAM_DIR/${base_name}.jpg"
        
        if [ ! -f "$img_file" ]; then
            echo "⚠️  Изображение не найдено: $img_file, пропускаем"
            continue
        fi
        
        # Копируем с именами 0.bmp, 1.bmp, ... и 0.pcd, 1.pcd, ...
        cp "$img_file" "$IMAGE_DIR/${FILE_INDEX}.bmp" 2>/dev/null || {
            # Если не получилось скопировать как BMP, конвертируем
            if command -v convert &> /dev/null; then
                convert "$img_file" "$IMAGE_DIR/${FILE_INDEX}.bmp"
            else
                # Используем Python для конвертации
                python3 -c "
import cv2
import sys
img = cv2.imread('$img_file')
if img is not None:
    cv2.imwrite('$IMAGE_DIR/${FILE_INDEX}.bmp', img)
    print('Converted: $img_file -> $IMAGE_DIR/${FILE_INDEX}.bmp')
else:
    print('Error reading: $img_file')
    sys.exit(1)
"
            fi
        }
        
        cp "$pcd_file" "$PCD_DIR/${FILE_INDEX}.pcd"
        
        if [ -f "$IMAGE_DIR/${FILE_INDEX}.bmp" ] && [ -f "$PCD_DIR/${FILE_INDEX}.pcd" ]; then
            COPIED=$((COPIED + 1))
            FILE_INDEX=$((FILE_INDEX + 1))
        else
            echo "⚠️  Ошибка копирования для $base_name"
        fi
    done
    
    echo "✅ Скопировано пар: $COPIED"
    echo ""
    
    # Создаем конфигурационный файл для калибровки
    CONFIG_FILE="catkin_ws/src/livox_camera_calib/config/multi_calib_${CAMERA}.yaml"
    CONFIG_FILE_FULL="$SCRIPT_DIR/$CONFIG_FILE"
    
    # Все камеры используют fisheye параметры
    mkdir -p "$(dirname "$CONFIG_FILE_FULL")"
    cat > "$CONFIG_FILE_FULL" <<EOF
common:
  image_path: /workspace/$OUTPUT_DIR/image
  pcd_path: /workspace/$OUTPUT_DIR/pcd
  result_path: /workspace/$RESULT_DIR/extrinsic.txt
  data_num: $COPIED
camera:
  # Параметры fisheye камеры (одинаковые для всех)
  camera_matrix: [$FX, 0.0, $CX,
                   0.0, $FY, $CY,
                   0.0, 0.0, 1.0]
  # Коэффициенты дисторсии fisheye (k1, k2, k3, k4)
  dist_coeffs: [$K1, $K2, $K3, $K4]
  width: $WIDTH
  height: $HEIGHT
calib:
  calib_config_file: /workspace/catkin_ws/src/livox_camera_calib/config/config_indoor_${CAMERA}.yaml
  use_rough_calib: true
EOF
    
    echo "✅ Создан конфиг: $CONFIG_FILE"
    
    # Создаем конфиг с начальной матрицей экстринсики
    EXTRINSIC_CONFIG="catkin_ws/src/livox_camera_calib/config/config_indoor_${CAMERA}.yaml"
    EXTRINSIC_CONFIG_FULL="$SCRIPT_DIR/$EXTRINSIC_CONFIG"
    
    # Получаем матрицу T_lidar_to_camera
    LIDAR_TO_CAM=$(compute_lidar_to_camera "$CAMERA" "" "")
    
    mkdir -p "$(dirname "$EXTRINSIC_CONFIG_FULL")"
    cat > "$EXTRINSIC_CONFIG_FULL" <<EOF
%YAML:1.0
---
ExtrinsicMat: !!opencv-matrix
  rows: 4
  cols: 4
  dt: d
  # Начальная матрица из /tf_static для $CAMERA камеры
  data: [$LIDAR_TO_CAM]
EOF
    
    echo "✅ Создан конфиг экстринсики: $EXTRINSIC_CONFIG"
    echo ""
    
    # Запускаем калибровку в Docker
    echo "🚀 Запуск калибровки для $CAMERA камеры..."
    echo ""
    
    export CONFIG_FILE_PATH="/workspace/$CONFIG_FILE"
    
    docker run --rm \
        -v "$SCRIPT_DIR:/workspace" \
        -w /workspace/catkin_ws \
        -e CONFIG_FILE_PATH \
        osrf/ros:noetic-desktop-full \
        bash -c "
            source /opt/ros/noetic/setup.bash && \
            source devel/setup.bash && \
            
            echo '📦 Установка зависимостей...'
            apt-get update -qq && apt-get install -y -qq \\
                libceres-dev \\
                libeigen3-dev \\
                libpcl-dev \\
                libopencv-dev \\
                python3-catkin-tools \\
                build-essential \\
                cmake \\
                git \\
                xvfb \\
                > /dev/null 2>&1
            
            echo '📦 Проверка workspace...'
            # Рабочая директория уже установлена как /workspace/catkin_ws
            
            echo '🔨 Пересборка workspace...'
            catkin_make 2>&1 | tail -30
            
            source devel/setup.bash
            
            echo ''
            echo '🖥️  Запуск виртуального дисплея (Xvfb)...'
            export DISPLAY=:99
            Xvfb :99 -screen 0 1024x768x24 > /tmp/xvfb.log 2>&1 &
            XVFB_PID=\$!
            sleep 2
            echo '✅ Виртуальный дисплей запущен (PID: \$XVFB_PID)'
            
            echo ''
            echo '🚀 Запуск roscore в фоне...'
            roscore > /tmp/roscore.log 2>&1 &
            ROSCORE_PID=\$!
            sleep 5
            
            echo '✅ roscore запущен (PID: \$ROSCORE_PID)'
            echo ''
            echo '═══════════════════════════════════════════════════════════════'
            echo 'НАЧАЛО MULTI-SCENE КАЛИБРОВКИ ДЛЯ $CAMERA КАМЕРЫ'
            echo '═══════════════════════════════════════════════════════════════'
            echo ''
            
            rosparam load \$CONFIG_FILE_PATH && \
            timeout 1800 rosrun livox_camera_calib lidar_camera_multi_calib || {
                EXIT_CODE=\$?
                kill \$ROSCORE_PID 2>/dev/null || true
                kill \$XVFB_PID 2>/dev/null || true
                pkill -f Xvfb 2>/dev/null || true
                exit \$EXIT_CODE
            }
            
            kill \$ROSCORE_PID 2>/dev/null || true
            kill \$XVFB_PID 2>/dev/null || true
            pkill -f Xvfb 2>/dev/null || true
        " 2>&1 | tee "$RESULT_DIR/calib_output.log"
    
    if [ -f "$RESULT_DIR/extrinsic.txt" ]; then
        echo ""
        echo "✅ Калибровка завершена для $CAMERA камеры!"
        echo "📁 Результаты в: $RESULT_DIR"
    else
        echo ""
        echo "⚠️  Калибровка не завершилась успешно для $CAMERA камеры"
        echo "📋 Проверьте логи: $RESULT_DIR/calib_output.log"
    fi
done

echo ""
echo "═══════════════════════════════════════════════════════════════"
echo "КАЛИБРОВКА ВСЕХ КАМЕР ЗАВЕРШЕНА"
echo "═══════════════════════════════════════════════════════════════"
echo ""
echo "📊 Обработано камер: ${#CAMERAS[@]}"
for CAMERA in "${CAMERAS[@]}"; do
    RESULT_DIR="results_multi_scene_${CAMERA}"
    if [ -f "$RESULT_DIR/extrinsic.txt" ]; then
        echo "✅ $CAMERA: результаты в $RESULT_DIR"
    else
        echo "⚠️  $CAMERA: калибровка не завершена"
    fi
done
echo ""

