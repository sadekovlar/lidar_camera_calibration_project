#!/bin/bash
# ============================================================================
# Пересборка проекта и регенерация изображений визуализации
# ============================================================================

set -e

SCRIPT_DIR="$(cd "$(dirname "${BASH_SOURCE[0]}")" && pwd)"
ROS_IMAGE="osrf/ros:noetic-desktop-full"

echo "═══════════════════════════════════════════════════════════════"
echo "ПЕРЕСБОРКА И РЕГЕНЕРАЦИЯ ИЗОБРАЖЕНИЙ"
echo "═══════════════════════════════════════════════════════════════"
echo ""

echo "📝 Код обновлен для сохранения изображений (init.png, opt.png)"
echo "🔨 Пересобираем проект..."
echo ""

docker run -it --rm \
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
        
        cd catkin_ws
        source /opt/ros/noetic/setup.bash
        
        echo '🔨 Пересборка проекта...'
        catkin_make 2>&1 | tail -30
        
        echo ''
        echo '✅ Проект пересобран!'
        echo ''
        echo 'Теперь запустите калибровку снова:'
        echo '  ./test_example_multi_docker.sh'
    "

echo ""
echo "═══════════════════════════════════════════════════════════════"
echo "✅ ГОТОВО"
echo "═══════════════════════════════════════════════════════════════"

