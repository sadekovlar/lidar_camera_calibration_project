#!/bin/bash
# Поиск шахматной доски используя Docker контейнер с ROS

echo "═══════════════════════════════════════════════════════════════"
echo "ПОИСК ШАХМАТНОЙ ДОСКИ В ИЗОБРАЖЕНИЯХ (Docker)"
echo "═══════════════════════════════════════════════════════════════"

# Находим существующий контейнер
CONTAINER=$(docker ps --format "{{.Names}}" | grep -E "ros|calib" | head -1)

if [ -z "$CONTAINER" ]; then
    echo "❌ Не найден запущенный ROS контейнер"
    echo "   Запустите сначала: ./run_calib_simple_docker.sh"
    exit 1
fi

echo "Используем контейнер: $CONTAINER"

# Устанавливаем OpenCV если нужно
echo "Проверка зависимостей..."
docker exec "$CONTAINER" bash -c "
    apt-get update -qq > /dev/null 2>&1 && \
    apt-get install -y -qq python3-opencv python3-pip python3-numpy > /dev/null 2>&1 && \
    pip3 install opencv-python > /dev/null 2>&1 && \
    echo '✅ Зависимости готовы'
"

# Запускаем поиск шахматной доски
echo ""
echo "Поиск шахматных досок..."
docker exec "$CONTAINER" python3 /workspace/find_chessboard.py

