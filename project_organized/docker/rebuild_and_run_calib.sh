#!/bin/bash
# Пересборка и запуск калибровки с улучшенными параметрами

SCRIPT_DIR="$(cd "$(dirname "${BASH_SOURCE[0]}")" && pwd)"
ROS_IMAGE="osrf/ros:noetic-desktop-full"

# Ищем запущенный контейнер
CONTAINER_ID=$(docker ps --filter "ancestor=$ROS_IMAGE" --format "{{.ID}}" | head -1)

if [ -z "$CONTAINER_ID" ]; then
    echo "⚠️  Контейнер не найден. Запускаю новый контейнер..."
    docker run -d --name ros-calib-temp \
        -v "$SCRIPT_DIR:/workspace" \
        -w /workspace \
        "$ROS_IMAGE" \
        tail -f /dev/null
    CONTAINER_ID=$(docker ps --filter "name=ros-calib-temp" --format "{{.ID}}" | head -1)
    sleep 2
    echo "✅ Контейнер запущен: $CONTAINER_ID"
fi

echo "═══════════════════════════════════════════════════════════════"
echo "ПЕРЕСБОРКА И ЗАПУСК КАЛИБРОВКИ С УЛУЧШЕННЫМИ ПАРАМЕТРАМИ"
echo "═══════════════════════════════════════════════════════════════"
echo ""
echo "Контейнер: $CONTAINER_ID"
echo ""

docker exec -it "$CONTAINER_ID" bash -c "
    cd /workspace/catkin_ws
    
    # Остановка roscore если запущен
    pkill -f roscore || true
    sleep 1
    
    echo '📦 Пересборка workspace...'
    source /opt/ros/noetic/setup.bash
    catkin_make 2>&1 | tail -20
    
    if [ \$? -ne 0 ]; then
        echo '❌ Ошибка сборки!'
        exit 1
    fi
    
    source devel/setup.bash
    
    echo ''
    echo '🚀 Запуск roscore...'
    export DISPLAY=:99
    Xvfb :99 -screen 0 1024x768x24 > /dev/null 2>&1 &
    sleep 2
    
    roscore > /tmp/roscore.log 2>&1 &
    ROSCORE_PID=\$!
    sleep 3
    
    echo '🎯 Запуск калибровки...'
    echo ''
    roslaunch livox_camera_calib calib_no_rviz.launch
    
    # Остановка roscore
    kill \$ROSCORE_PID 2>/dev/null || true
    pkill -f Xvfb || true
"

# Очистка временного контейнера если был создан
if [ -n "$(docker ps -a --filter "name=ros-calib-temp" --format "{{.ID}}")" ]; then
    echo ""
    echo "Остановка временного контейнера..."
    docker stop ros-calib-temp > /dev/null 2>&1
    docker rm ros-calib-temp > /dev/null 2>&1
fi

echo ""
echo "═══════════════════════════════════════════════════════════════"
echo "✅ Калибровка завершена!"
echo "Проверьте результаты:"
echo "  - data/calib/init.png"
echo "  - data/calib/opt.png"
echo "  - data/calib/extrinsic.txt"
echo ""
echo "Проверьте логи на наличие:"
echo "  - [DEBUG COLOR] - статистика фильтрации в colorCloud"
echo "  - [DEBUG] - статистика проекции"
echo "═══════════════════════════════════════════════════════════════"

