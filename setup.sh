#!/bin/bash
# Автоматическая установка проекта калибровки LiDAR-Камера

set -e

SCRIPT_DIR="$(cd "$(dirname "${BASH_SOURCE[0]}")" && pwd)"
cd "$SCRIPT_DIR"

echo "═══════════════════════════════════════════════════════════════"
echo "УСТАНОВКА ПРОЕКТА КАЛИБРОВКИ LIDAR-КАМЕРА"
echo "═══════════════════════════════════════════════════════════════"
echo ""

# Шаг 1: Проверка Docker
echo "📋 Шаг 1/3: Проверка Docker..."
if ! command -v docker &> /dev/null; then
    echo "❌ Docker не найден!"
    echo "   Установите Docker: https://docs.docker.com/get-docker/"
    exit 1
fi

if ! docker ps &> /dev/null; then
    echo "❌ Docker не запущен или нет прав доступа!"
    echo "   Запустите Docker или добавьте пользователя в группу docker:"
    echo "   sudo usermod -aG docker \$USER"
    echo "   newgrp docker"
    exit 1
fi

DOCKER_VERSION=$(docker --version)
echo "✅ Docker найден: $DOCKER_VERSION"
echo ""

# Шаг 2: Получение исходного кода livox_camera_calib
echo "📋 Шаг 2/3: Получение исходного кода livox_camera_calib..."

LIVOX_DIR="catkin_ws/src/livox_camera_calib"
if [ ! -d "$LIVOX_DIR" ]; then
    echo "   Исходный код не найден, клонируем репозиторий..."
    
    if ! command -v git &> /dev/null; then
        echo "❌ Git не найден!"
        echo "   Установите Git: sudo apt-get install git"
        exit 1
    fi
    
    mkdir -p catkin_ws/src
    cd catkin_ws/src
    
    echo "   Клонирование https://github.com/hku-mars/livox_camera_calib.git..."
    if git clone https://github.com/hku-mars/livox_camera_calib.git; then
        echo "✅ Исходный код успешно скачан"
    else
        echo "❌ Ошибка при клонировании репозитория!"
        exit 1
    fi
    
    cd "$SCRIPT_DIR"
else
    echo "✅ Исходный код уже присутствует: $LIVOX_DIR"
fi
echo ""

# Шаг 3: Сборка Docker образа
echo "📋 Шаг 3/3: Сборка Docker образа mlcc_calib:latest..."
echo "   Это может занять 10-20 минут..."
echo ""

if [ ! -f "project_organized/docker/build_mlcc_calib.sh" ]; then
    echo "❌ Скрипт сборки не найден: project_organized/docker/build_mlcc_calib.sh"
    exit 1
fi

chmod +x project_organized/docker/build_mlcc_calib.sh

if ./project_organized/docker/build_mlcc_calib.sh; then
    echo ""
    echo "═══════════════════════════════════════════════════════════════"
    echo "✅ УСТАНОВКА ЗАВЕРШЕНА УСПЕШНО!"
    echo "═══════════════════════════════════════════════════════════════"
    echo ""
    echo "📚 Дальнейшие шаги:"
    echo ""
    echo "1. Прочитайте методичку:"
    echo "   cat project_organized/Методичка_калибровки.md"
    echo ""
    echo "2. Для запуска Python скриптов используйте:"
    echo "   docker run --rm --entrypoint /bin/bash \\"
    echo "       -v \$(pwd):/workspace -w /workspace mlcc_calib:latest \\"
    echo "       -c \"python3 project_organized/scripts/СКРИПТ.py\""
    echo ""
    echo "3. Или создайте алиас для упрощения:"
    echo "   alias run-python='docker run --rm --entrypoint /bin/bash -v \$(pwd):/workspace -w /workspace mlcc_calib:latest -c'"
    echo "   run-python \"python3 project_organized/scripts/print_extrinsic_matrix.py\""
    echo ""
    echo "📖 Подробная документация:"
    echo "   - project_organized/Методичка_калибровки.md - полная методичка"
    echo "   - project_organized/Входные_данные.md - описание данных"
    echo "   - project_organized/Отчет_результаты.md - результаты калибровки"
    echo ""
else
    echo ""
    echo "❌ Ошибка при сборке Docker образа!"
    exit 1
fi







