#!/bin/bash
# ============================================================================
# ДВУХЭТАПНАЯ КАЛИБРОВКА TARGETLESS (Docker версия)
# Точность: 2-5 см, <0.3° без использования шахматной доски
# ============================================================================

set -e  # Остановка при ошибке

# Определяем, работаем ли в Docker или на хосте
if [ -d "/workspace" ]; then
    # Docker окружение
    WORKSPACE="/workspace"
    IS_DOCKER=true
else
    # Локальное окружение
    WORKSPACE="$(cd "$(dirname "$0")/../.." && pwd)"
    IS_DOCKER=false
fi

# Проверяем аргументы
if [ -z "$1" ]; then
    echo "Использование: $0 <config_file.yaml>"
    echo "Пример: $0 config/targetless_best.yaml"
    exit 1
fi

CONFIG_FILE="$1"

echo "═══════════════════════════════════════════════════════════════"
echo "ДВУХЭТАПНАЯ TARGETLESS КАЛИБРОВКА"
echo "═══════════════════════════════════════════════════════════════"
echo "Исходный путь к config: $CONFIG_FILE"
echo ""

# Получаем путь к config файлу
if [[ "$CONFIG_FILE" != /* ]]; then
    # Относительный путь
    if [ "$IS_DOCKER" = true ]; then
        # В Docker - относительно /workspace/catkin_ws/src/livox_camera_calib
        if [ -f "/workspace/catkin_ws/src/livox_camera_calib/$CONFIG_FILE" ]; then
            CONFIG_FILE="/workspace/catkin_ws/src/livox_camera_calib/$CONFIG_FILE"
        else
            # Пробуем относительно текущей директории
            CONFIG_FILE="$(pwd)/$CONFIG_FILE"
        fi
    else
        # На хосте - относительно текущей директории
        CONFIG_FILE="$(cd "$(dirname "$0")" && pwd)/$CONFIG_FILE"
    fi
fi

# Проверяем существование файла ПОСЛЕ преобразования пути
if [ ! -f "$CONFIG_FILE" ]; then
    echo "❌ Ошибка: файл конфигурации не найден: $CONFIG_FILE"
    echo "   Текущая директория: $(pwd)"
    echo "   IS_DOCKER: $IS_DOCKER"
    if [ "$IS_DOCKER" = true ]; then
        echo "   Доступные config файлы:"
        ls -la /workspace/catkin_ws/src/livox_camera_calib/config/ 2>/dev/null || echo "   (не удалось прочитать директорию)"
    fi
    exit 1
fi

echo "✅ Используется config файл: $CONFIG_FILE"
echo ""

# Определяем путь к пакету
if [ "$IS_DOCKER" = true ]; then
    PACKAGE_PATH="/workspace/catkin_ws/src/livox_camera_calib"
    CONFIG_RELATIVE=$(echo "$CONFIG_FILE" | sed "s|$PACKAGE_PATH/||")
else
    PACKAGE_PATH=$(rospack find livox_camera_calib 2>/dev/null || echo "")
    if [ -z "$PACKAGE_PATH" ]; then
        echo "⚠️  rospack не найден, используем текущую директорию"
        PACKAGE_PATH="$(cd "$(dirname "$0")" && pwd)"
    fi
    CONFIG_RELATIVE=$(echo "$CONFIG_FILE" | sed "s|$PACKAGE_PATH/||")
fi

echo "═══════════════════════════════════════════════════════════════"
echo "ЭТАП 1: ГРУБАЯ КАЛИБРОВКА"
echo "═══════════════════════════════════════════════════════════════"
echo "Запуск первой калибровки..."
echo ""

# Запускаем первый этап
if [ "$IS_DOCKER" = true ]; then
    # В Docker - запускаем через roslaunch внутри контейнера
    echo "Запуск в Docker контейнере..."
    cd "$PACKAGE_PATH"
    source /opt/ros/noetic/setup.bash
    source /workspace/catkin_ws/devel/setup.bash
    # Используем полный путь к config файлу
    roslaunch livox_camera_calib single.launch calib_file:="$CONFIG_FILE"
else
    roslaunch livox_camera_calib single.launch calib_file:="$CONFIG_RELATIVE"
fi

# Ждем завершения
sleep 2

# Ищем сохраненный файл refined_extrinsic
if [ "$IS_DOCKER" = true ]; then
    RESULT_DIR="/workspace/data/calib"
else
    RESULT_DIR=$(rosparam get /common/result_file 2>/dev/null | xargs dirname 2>/dev/null || echo "")
    if [ -z "$RESULT_DIR" ]; then
        RESULT_DIR="$(rospack find livox_camera_calib)/result"
    fi
fi

REFINED_FILE="${RESULT_DIR}/extrinsic_refined.yaml"
if [ ! -f "$REFINED_FILE" ]; then
    # Пробуем найти в других местах
    REFINED_FILE=$(find "$(rospack find livox_camera_calib)" -name "*refined.yaml" -type f | head -1)
fi

if [ -f "$REFINED_FILE" ]; then
    echo ""
    echo "✅ Первый этап завершен!"
    echo "📁 Результат сохранен: $REFINED_FILE"
    echo ""
    
    # Копируем матрицу в config файл как initial_guess
    echo "═══════════════════════════════════════════════════════════════"
    echo "ОБНОВЛЕНИЕ НАЧАЛЬНОЙ МАТРИЦЫ"
    echo "═══════════════════════════════════════════════════════════════"
    
    # Создаем backup оригинального config
    BACKUP_FILE="${CONFIG_FILE}.backup"
    cp "$CONFIG_FILE" "$BACKUP_FILE"
    echo "✅ Создан backup: $BACKUP_FILE"
    
    # Обновляем ExtrinsicMat в config файле
    # Используем Python с обработкой ошибок
    if python3 -c "import cv2" 2>/dev/null; then
        python3 << 'PYEOF'
import cv2
import sys
import re
import os

config_file = "$CONFIG_FILE"
refined_file = "$REFINED_FILE"

# Загружаем refined матрицу
fs = cv2.FileStorage(refined_file, cv2.FileStorage.READ)
if not fs.isOpened():
    print(f"❌ Не удалось открыть: {refined_file}")
    sys.exit(1)

extrinsic_mat = fs.getNode("ExtrinsicMat").mat()
fs.release()

# Формируем строку данных для YAML
data_str = ", ".join([f"{extrinsic_mat[i,j]:.6f}" for i in range(4) for j in range(4)])

# Читаем config файл
with open(config_file, 'r') as f:
    content = f.read()

# Заменяем ExtrinsicMat в YAML используя регулярные выражения
# Ищем блок ExtrinsicMat и заменяем data
pattern = r'(ExtrinsicMat: !!opencv-matrix\s+rows: 4\s+cols: 4\s+dt: d\s+data: \[)([^\]]+)(\])'
replacement = f'\\1{data_str}\\3'

new_content = re.sub(pattern, replacement, content, flags=re.MULTILINE)

# Если не нашли точный паттерн, пробуем более гибкий
if new_content == content:
    pattern = r'(data: \[)([^\]]+)(\])'
    new_content = re.sub(pattern, f'\\1{data_str}\\3', content)

# Сохраняем обновленный config
with open(config_file, 'w') as f:
    f.write(new_content)

print(f"✅ Обновлен ExtrinsicMat в: {config_file}")
PYEOF
    else
        echo "⚠️  Python/OpenCV не доступен, пропускаем обновление config"
        echo "   Матрица уже сохранена в: $REFINED_FILE"
    fi
    
    echo ""
    echo "═══════════════════════════════════════════════════════════════"
    echo "ЭТАП 2: ТОЧНАЯ КАЛИБРОВКА (REFINE)"
    echo "═══════════════════════════════════════════════════════════════"
    echo "Запуск refine этапа с улучшенной начальной матрицей..."
    echo ""
    
    # Запускаем второй этап (refine)
    if [ "$IS_DOCKER" = true ]; then
        cd "$PACKAGE_PATH"
        source /opt/ros/noetic/setup.bash
        source /workspace/catkin_ws/devel/setup.bash
        # Используем полный путь к config файлу
        roslaunch livox_camera_calib single_refine.launch calib_file:="$CONFIG_FILE"
    else
        roslaunch livox_camera_calib single_refine.launch calib_file:="$CONFIG_RELATIVE"
    fi
    
    echo ""
    echo "═══════════════════════════════════════════════════════════════"
    echo "✅ КАЛИБРОВКА ЗАВЕРШЕНА!"
    echo "═══════════════════════════════════════════════════════════════"
    echo "Финальный результат сохранен в: $(rosparam get /common/result_file)"
    echo ""
    
else
    echo "⚠️  Файл refined_extrinsic.yaml не найден"
    echo "   Продолжаем без второго этапа..."
    echo "   Результат первого этапа: $(rosparam get /common/result_file)"
fi

