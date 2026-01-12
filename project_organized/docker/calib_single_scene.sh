#!/bin/bash
# Калибровка на конкретных файлах: изображение + облако точек

set -e

SCRIPT_DIR="$(cd "$(dirname "${BASH_SOURCE[0]}")" && pwd)"
IMAGE_FILE="${1:-camera_frontImage_calib.png}"
PCD_FILE="${2:-pointcloud_1763604541_livox.pcd}"
CONFIG_DIR="$SCRIPT_DIR/catkin_ws/src/livox_camera_calib/config"
RESULTS_DIR="$SCRIPT_DIR/results_single_scene"
ROS_IMAGE="osrf/ros:noetic-desktop-full"

echo "═══════════════════════════════════════════════════════════════"
echo "КАЛИБРОВКА LIDAR-КАМЕРА (ОДНА СЦЕНА)"
echo "═══════════════════════════════════════════════════════════════"
echo ""

# Проверяем наличие файлов
IMAGE_PATH="$SCRIPT_DIR/$IMAGE_FILE"
PCD_PATH="$SCRIPT_DIR/$PCD_FILE"

if [ ! -f "$IMAGE_PATH" ]; then
    echo "❌ Изображение не найдено: $IMAGE_PATH"
    exit 1
fi

if [ ! -f "$PCD_PATH" ]; then
    echo "❌ Облако точек не найдено: $PCD_PATH"
    exit 1
fi

echo "✅ Найдены файлы:"
echo "   Изображение: $IMAGE_FILE ($(du -h "$IMAGE_PATH" | cut -f1))"
echo "   Облако точек: $PCD_FILE ($(du -h "$PCD_PATH" | cut -f1))"
echo ""

# Создаем директорию для результатов
mkdir -p "$RESULTS_DIR"

# Создаем конфиг
TEMP_CONFIG="$CONFIG_DIR/calib.yaml"
cat > "$TEMP_CONFIG" << EOF
common:
  image_file: /workspace/$IMAGE_FILE
  pcd_file: /workspace/$PCD_FILE
  result_file: /workspace/results_single_scene/extrinsic.txt
camera:
  # Параметры камеры (нужно настроить для вашей камеры)
  # Эти параметры можно получить из калибровки камеры или из метаданных rosbag2
  camera_matrix:
  - 682.225
  - 0.0
  - 479.1635
  - 0.0
  - 683.23
  - 267.537
  - 0.0
  - 0.0
  - 1.0
  dist_coeffs:
  - 0.0958277
  - -0.198233
  - -0.000147133
  - -0.000430056
  - 0.0
calib:
  calib_config_file: /workspace/catkin_ws/src/livox_camera_calib/config/config_outdoor.yaml
  use_rough_calib: true
EOF

echo "📝 Создан конфигурационный файл: $TEMP_CONFIG"
echo "⚠️  ВАЖНО: Параметры камеры могут потребовать настройки!"
echo ""

# Запускаем калибровку в Docker
echo "🐳 Запуск калибровки в Docker..."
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
        
        # Проверяем наличие launch файла
        if [ ! -f src/livox_camera_calib/launch/calib.launch ]; then
            echo '❌ Launch файл не найден!'
            exit 1
        fi
        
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
        echo 'НАЧАЛО КАЛИБРОВКИ'
        echo '═══════════════════════════════════════════════════════════════'
        echo ''
        
        # Запуск калибровки
        timeout 1800 roslaunch livox_camera_calib calib.launch || {
            EXIT_CODE=\$?
            echo ''
            if [ \$EXIT_CODE -eq 124 ]; then
                echo '⚠️  Калибровка превысила таймаут (30 минут)'
            else
                echo '⚠️  Калибровка завершилась с ошибкой (код: \$EXIT_CODE)'
            fi
            kill \$ROSCORE_PID 2>/dev/null || true
            kill \$XVFB_PID 2>/dev/null || true
            pkill -f Xvfb 2>/dev/null || true
            exit \$EXIT_CODE
        }
        
        # Остановка процессов
        echo ''
        echo '🛑 Остановка процессов...'
        kill \$ROSCORE_PID 2>/dev/null || true
        kill \$XVFB_PID 2>/dev/null || true
        pkill -f Xvfb 2>/dev/null || true
        sleep 2
        
        echo ''
        echo '✅ Калибровка завершена!'
    "

# Проверяем результаты
if [ -f "$RESULTS_DIR/extrinsic.txt" ]; then
    echo ""
    echo "═══════════════════════════════════════════════════════════════"
    echo "✅ РЕЗУЛЬТАТЫ СОХРАНЕНЫ"
    echo "═══════════════════════════════════════════════════════════════"
    echo ""
    echo "📄 Матрица калибровки:"
    cat "$RESULTS_DIR/extrinsic.txt"
    echo ""
    echo "📁 Все результаты в: $RESULTS_DIR"
    if [ -f "$RESULTS_DIR/init.png" ]; then
        echo "   - init.png (начальная проекция)"
    fi
    if [ -f "$RESULTS_DIR/opt.png" ]; then
        echo "   - opt.png (оптимизированная проекция)"
    fi
else
    echo ""
    echo "⚠️  Результаты не найдены. Проверьте логи выше."
fi

