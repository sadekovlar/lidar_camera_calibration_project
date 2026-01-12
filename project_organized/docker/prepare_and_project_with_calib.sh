#!/bin/bash
# Подготовка данных и проекция точек с помощью livox_camera_calib

set +e

SCRIPT_DIR="$(cd "$(dirname "${BASH_SOURCE[0]}")" && pwd)"
SYNCED_DIR="${1:-data/left_camera_time_range}"
CAMERA="${2:-left}"
OUTPUT_DIR="${3:-data/multi_scene_${CAMERA}}"

echo "═══════════════════════════════════════════════════════════════"
echo "ПОДГОТОВКА ДАННЫХ И ПРОЕКЦИЯ С LIVOX_CAMERA_CALIB"
echo "═══════════════════════════════════════════════════════════════"
echo ""
echo "📂 Директория с синхронизированными парами: $SYNCED_DIR"
echo "📷 Камера: $CAMERA"
echo "📁 Выходная директория: $OUTPUT_DIR"
echo ""

# Проверяем наличие директорий
LIDAR_DIR="$SYNCED_DIR/lidar"
CAM_DIR="$SYNCED_DIR/cam_$CAMERA"

if [ ! -d "$LIDAR_DIR" ]; then
    echo "❌ Директория с облаками точек не найдена: $LIDAR_DIR"
    exit 1
fi

if [ ! -d "$CAM_DIR" ]; then
    echo "❌ Директория с изображениями не найдена: $CAM_DIR"
    exit 1
fi

# Создаем выходные директории
IMAGE_DIR="$OUTPUT_DIR/image"
PCD_DIR="$OUTPUT_DIR/pcd"
mkdir -p "$IMAGE_DIR" "$PCD_DIR"

echo "📁 Входная директория: $SYNCED_DIR"
echo "📁 Выходная директория: $OUTPUT_DIR"
echo ""

# Находим все PCD файлы и сортируем по имени (timestamp)
PCD_FILES=($(ls "$LIDAR_DIR"/*.pcd 2>/dev/null | sort))
NUM_SCENES=${#PCD_FILES[@]}

if [ $NUM_SCENES -eq 0 ]; then
    echo "❌ Облака точек не найдены в $LIDAR_DIR"
    exit 1
fi

echo "📊 Найдено пар: $NUM_SCENES"
echo ""

# Копируем файлы с правильными именами
COPIED=0
FILE_INDEX=0  # Отдельный счетчик для нумерации файлов
for pcd_file in "${PCD_FILES[@]}"; do
    base_name=$(basename "$pcd_file" .pcd)
    
    # Находим соответствующее изображение
    img_file="$CAM_DIR/${base_name}.jpg"
    
    if [ ! -f "$img_file" ]; then
        echo "⚠️  Изображение не найдено: $img_file, пропускаем"
        continue
    fi
    
    # Копируем с именами 0.bmp, 1.bmp, ... и 0.pcd, 1.pcd, ...
    # Используем FILE_INDEX вместо индекса массива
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
        FILE_INDEX=$((FILE_INDEX + 1))  # Увеличиваем только при успешном копировании
    else
        echo "⚠️  Ошибка копирования для $base_name"
    fi
done

echo "✅ Скопировано пар: $COPIED"
echo ""

# Создаем конфигурационный файл для калибровки
CONFIG_FILE="catkin_ws/src/livox_camera_calib/config/multi_calib_${CAMERA}.yaml"
CONFIG_FILE_FULL="$SCRIPT_DIR/$CONFIG_FILE"

# Параметры камеры (left и right имеют одинаковые параметры из MCAP)
if [ "$CAMERA" == "left" ] || [ "$CAMERA" == "right" ]; then
    # Параметры fisheye камеры из MCAP
    FX=464.650
    FY=466.252
    CX=480.834
    CY=263.607
    DIST_COEFFS="[-0.0378, 0.00205, -0.00642, 0.00363, 0.0]"
    WIDTH=960
    HEIGHT=540
else
    # Параметры front камеры (стандартная модель)
    FX=682.225
    FY=683.23
    CX=479.1635
    CY=267.537
    DIST_COEFFS="[0.0958277, -0.198233, -0.000147133, -0.000430056, 0.0]"
    WIDTH=960
    HEIGHT=540
fi

mkdir -p "$(dirname "$CONFIG_FILE_FULL")"
cat > "$CONFIG_FILE_FULL" << EOF
common:
  image_path: /workspace/$OUTPUT_DIR/image
  pcd_path: /workspace/$OUTPUT_DIR/pcd
  result_path: /workspace/results_multi_scene_${CAMERA}/extrinsic.txt
  data_num: $COPIED
camera:
  # Параметры камеры для ${CAMERA}Image
  camera_matrix: [$FX, 0.0, $CX,
                  0.0, $FY, $CY,
                  0.0, 0.0, 1.0]
  dist_coeffs: $DIST_COEFFS
calib:
  calib_config_file: /workspace/catkin_ws/src/livox_camera_calib/config/config_indoor_${CAMERA}.yaml
  use_rough_calib: true
EOF

echo "✅ Создан конфигурационный файл: $CONFIG_FILE_FULL"
echo ""

# Создаем конфигурационный файл для калибровки (config_indoor)
CALIB_CONFIG_FILE="$SCRIPT_DIR/catkin_ws/src/livox_camera_calib/config/config_indoor_${CAMERA}.yaml"

# Вычисляем начальную матрицу экстринсики из /tf_static
# Используем захардкоженные значения из /tf_static для каждой камеры
echo "📐 Использование матрицы экстринсики из /tf_static..."

if [ "$CAMERA" == "left" ]; then
    # Матрица экстринсики для left камеры (вычислена из /tf_static)
    # base_link_ar13 -> leftSideImage и base_link_ar13 -> minsEth_livox
    EXTRINSIC_MATRIX="[-0.000098, -0.558903, -0.829233, 1.297677,
         0.000145, 0.829233, -0.558903, 0.063957,
         1.000000, -0.000175, 0.000000, 1.550108,
         0.000000, 0.000000, 0.000000, 1.000000]"
elif [ "$CAMERA" == "right" ]; then
    # Матрица экстринсики для right камеры (вычислена из /tf_static)
    # base_link_ar13 -> rightSideImage и base_link_ar13 -> minsEth_livox
    EXTRINSIC_MATRIX="[0.000098, 0.558903, 0.829233, -1.297677,
        -0.000145, -0.829233, 0.558903, -0.863957,
         1.000000, -0.000175, 0.000000, 1.550108,
         0.000000, 0.000000, 0.000000, 1.000000]"
else
    # Front камера (дефолтная)
    EXTRINSIC_MATRIX="[0.000080, -1.000000, 0.000054, 0.000000,
         0.829268, 0.000096, 0.558851, 0.620000,
        -0.558851, 0.000000, 0.829268, 1.750000,
         0.000000, 0.000000, 0.000000, 1.000000]"
fi

cat > "$CALIB_CONFIG_FILE" << EOF
%YAML:1.0

PointCloudTopic: "/livox/lidar"
ImageTopic: "/camera/${CAMERA}Image/image_raw"

ExtrinsicMat: !!opencv-matrix
  rows: 4
  cols: 4
  dt: d
  data: $EXTRINSIC_MATRIX

Canny.gray_threshold: 10
Canny.len_threshold: 200

Voxel.size: 0.5
Voxel.down_sample_size: 0.05
Plane.min_points_size: 20
Plane.normal_theta_min: 30
Plane.normal_theta_max: 150
Plane.max_size: 10
Ransac.dis_threshold: 0.03
Edge.min_dis_threshold: 0.05
Edge.max_dis_threshold: 0.1
Ransac.iter_num: 500
Color.dense: 1
Color.intensity_threshold: 0.0
EOF

echo "✅ Создан конфигурационный файл калибровки: $CALIB_CONFIG_FILE"
echo ""

# Создаем директорию для результатов
RESULT_DIR="$SCRIPT_DIR/results_multi_scene_${CAMERA}"
mkdir -p "$RESULT_DIR"

echo "🚀 Запуск калибровки для создания проекций..."
echo ""

# Запускаем калибровку через Docker
cd "$SCRIPT_DIR"

if command -v docker &> /dev/null; then
    # Проверяем, что файл существует перед запуском
    if [ ! -f "$CONFIG_FILE_FULL" ]; then
        echo "❌ Конфигурационный файл не найден: $CONFIG_FILE_FULL"
        exit 1
    fi
    
    echo "📋 Используемый конфиг: /workspace/$CONFIG_FILE"
    # Используем переменную окружения для передачи пути к конфигу
    export CONFIG_FILE_PATH="/workspace/$CONFIG_FILE"
    docker run --rm \
        -v "$SCRIPT_DIR:/workspace" \
        -w /workspace \
        -e CONFIG_FILE_PATH \
        osrf/ros:noetic-desktop-full \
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
        echo '✅ Виртуальный дисплей запущен (PID: '\$XVFB_PID')'
        
        echo ''
        echo '🚀 Запуск roscore в фоне...'
        roscore > /tmp/roscore.log 2>&1 &
        ROSCORE_PID=\$!
        sleep 5
        
        echo '✅ roscore запущен (PID: '\$ROSCORE_PID')'
        echo ''
        echo '═══════════════════════════════════════════════════════════════'
        echo 'НАЧАЛО MULTI-SCENE КАЛИБРОВКИ'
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
    " 2>&1 | tee "$RESULT_DIR/calib_output.log" | tail -100
else
    echo "❌ Docker не найден. Установите Docker для запуска калибровки."
    exit 1
fi

echo ""
echo "✅ Проекции созданы!"
echo "📁 Результаты в: $RESULT_DIR"
echo "   - init_*.png - проекции с начальной матрицей"
echo "   - opt_*.png - проекции после оптимизации"
echo ""

