#!/bin/bash
# Скрипт для перегенерации улучшенных изображений калибровки

SCRIPT_DIR="$(cd "$(dirname "${BASH_SOURCE[0]}")" && pwd)"
ROS_IMAGE="osrf/ros:noetic-desktop-full"

# Ищем запущенный контейнер
CONTAINER_ID=$(docker ps --filter "ancestor=$ROS_IMAGE" --format "{{.ID}}" | head -1)

# Если не найден запущенный, ищем остановленный
if [ -z "$CONTAINER_ID" ]; then
    CONTAINER_ID=$(docker ps -a --filter "ancestor=$ROS_IMAGE" --format "{{.ID}}" | head -1)
    if [ -n "$CONTAINER_ID" ]; then
        echo "Найден остановленный контейнер, запускаю..."
        docker start "$CONTAINER_ID"
        sleep 2
    fi
fi

# Если все еще не найден, создаем новый
if [ -z "$CONTAINER_ID" ]; then
    echo "Контейнер не найден. Создаю новый..."
    docker run -d --name ros-calib-$(date +%s) \
        -v "$SCRIPT_DIR:/workspace" \
        -w /workspace \
        "$ROS_IMAGE" \
        tail -f /dev/null
    CONTAINER_ID=$(docker ps --filter "ancestor=$ROS_IMAGE" --format "{{.ID}}" | head -1)
    sleep 2
    echo "✅ Контейнер создан: $CONTAINER_ID"
    
    # Устанавливаем Ceres Solver (необходим для калибровки)
    echo "Установка Ceres Solver..."
    docker exec "$CONTAINER_ID" bash -c "apt-get update -qq && apt-get install -y -qq libceres-dev > /dev/null 2>&1 && echo '✅ Ceres установлен'"
fi

echo "=== Перегенерация улучшенных изображений калибровки ==="
echo ""

docker exec "$CONTAINER_ID" bash -c "
    cd /workspace/catkin_ws
    source /opt/ros/noetic/setup.bash
    
    # Пересборка workspace (на случай изменений в коде)
    echo 'Пересборка workspace...'
    catkin_make 2>&1 | tail -10
    
    source devel/setup.bash
    
    # Запуск roscore если не запущен
    if ! pgrep -x roscore > /dev/null; then
        echo 'Запуск roscore...'
        export DISPLAY=:99
        Xvfb :99 -screen 0 1024x768x24 > /dev/null 2>&1 &
        sleep 1
        roscore > /tmp/roscore.log 2>&1 &
        sleep 3
    fi
    
    echo 'Запуск калибровки для генерации улучшенных изображений...'
    echo ''
    roslaunch livox_camera_calib calib_no_rviz.launch
" 2>&1 | tee calib.log

echo ""
echo "✓ Готово! Улучшенные изображения сохранены в:"
echo "  - data/calib/init.png"
echo "  - data/calib/opt.png"


