#!/bin/bash
# Multi-scene калибровка LiDAR-камера

set -e

SCRIPT_DIR="$(cd "$(dirname "${BASH_SOURCE[0]}")" && pwd)"
CONFIG_DIR="$SCRIPT_DIR/catkin_ws/src/livox_camera_calib/config"
RESULTS_DIR="$SCRIPT_DIR/results_multi_scene"
ROS_IMAGE="osrf/ros:noetic-desktop-full"

# Количество сцен (по умолчанию 2)
DATA_NUM="${1:-2}"

echo "═══════════════════════════════════════════════════════════════"
echo "КАЛИБРОВКА LIDAR-КАМЕРА (MULTI-SCENE)"
echo "═══════════════════════════════════════════════════════════════"
echo ""

# Проверяем наличие данных
IMAGE_DIR="$SCRIPT_DIR/data/multi_scene/image"
PCD_DIR="$SCRIPT_DIR/data/multi_scene/pcd"

if [ ! -d "$IMAGE_DIR" ]; then
    echo "❌ Директория с изображениями не найдена: $IMAGE_DIR"
    echo "   Запустите сначала: ./prepare_multi_scene.sh"
    exit 1
fi

if [ ! -d "$PCD_DIR" ]; then
    echo "❌ Директория с облаками точек не найдена: $PCD_DIR"
    echo "   Запустите сначала: ./prepare_multi_scene.sh"
    exit 1
fi

# Проверяем наличие файлов
echo "📋 Проверка данных..."
for i in $(seq 0 $((DATA_NUM - 1))); do
    image_file="${IMAGE_DIR}/${i}.bmp"
    pcd_file="${PCD_DIR}/${i}.pcd"
    
    if [ ! -f "$image_file" ]; then
        echo "   ⚠️  Изображение [$i] не найдено: ${i}.bmp"
    else
        echo "   ✅ [$i] ${i}.bmp ($(du -h "$image_file" | cut -f1))"
    fi
    
    if [ ! -f "$pcd_file" ]; then
        echo "   ⚠️  Облако точек [$i] не найдено: ${i}.pcd"
    else
        echo "   ✅ [$i] ${i}.pcd ($(du -h "$pcd_file" | cut -f1))"
    fi
done
echo ""

# Создаем директорию для результатов
mkdir -p "$RESULTS_DIR"

# Создаем конфиг для multi-scene калибровки
TEMP_CONFIG="$CONFIG_DIR/multi_calib.yaml"
cat > "$TEMP_CONFIG" << EOF
common:
  image_path: /workspace/data/multi_scene/image
  pcd_path: /workspace/data/multi_scene/pcd
  result_path: /workspace/results_multi_scene/extrinsic.txt
  data_num: ${DATA_NUM}
camera:
  # Параметры камеры для frontImage (стандартная модель, не fisheye)
  # Размер: зависит от камеры
  camera_matrix: [682.225, 0.0, 479.1635,
                   0.0, 683.23, 267.537,
                   0.0, 0.0, 1.0]
  # Коэффициенты дисторсии для стандартной модели (k1, k2, p1, p2, k3)
  dist_coeffs: [0.0958277, -0.198233, -0.000147133, -0.000430056, 0.0]
calib:
  calib_config_file: /workspace/catkin_ws/src/livox_camera_calib/config/config_indoor.yaml
  use_rough_calib: true
EOF

echo "✅ Конфигурация создана: $TEMP_CONFIG"
echo ""

# Запускаем калибровку в Docker
echo "🚀 Запуск multi-scene калибровки..."
echo ""

docker run --rm \
    -v "$SCRIPT_DIR:/workspace" \
    -w /workspace \
    "$ROS_IMAGE" \
    bash -c "
        set -e
        source /opt/ros/noetic/setup.bash
        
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
        cd catkin_ws
        
        # Пересобираем workspace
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
        echo 'НАЧАЛО MULTI-SCENE КАЛИБРОВКИ'
        echo '═══════════════════════════════════════════════════════════════'
        echo ''
        
        rosparam load /workspace/catkin_ws/src/livox_camera_calib/config/multi_calib.yaml && \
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
    " 2>&1 | tee "$RESULTS_DIR/calib_output.log"

echo ""
if [ -f "$RESULTS_DIR/extrinsic.txt" ]; then
    echo "✅ Калибровка завершена!"
    echo "   Результат: $RESULTS_DIR/extrinsic.txt"
    echo ""
    echo "📊 Матрица экстринсики:"
    cat "$RESULTS_DIR/extrinsic.txt"
    echo ""
    
    # Проверяем наличие проекционных изображений
    if [ -d "$RESULTS_DIR/init" ] || [ -d "$RESULTS_DIR/opt" ]; then
        echo "🖼️  Проекционные изображения:"
        if [ -d "$RESULTS_DIR/init" ]; then
            echo "   Начальные: $RESULTS_DIR/init/"
            ls -lh "$RESULTS_DIR/init/" | tail -n +2
        fi
        if [ -d "$RESULTS_DIR/opt" ]; then
            echo "   Оптимизированные: $RESULTS_DIR/opt/"
            ls -lh "$RESULTS_DIR/opt/" | tail -n +2
        fi
    fi
else
    echo "❌ Калибровка не завершилась успешно. Проверьте лог: $RESULTS_DIR/calib_output.log"
    exit 1
fi

