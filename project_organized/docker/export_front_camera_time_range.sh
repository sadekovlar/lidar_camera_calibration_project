#!/bin/bash
# Экспорт синхронизированных пар для front камеры в заданном временном диапазоне

SCRIPT_DIR="$(cd "$(dirname "${BASH_SOURCE[0]}")" && pwd)"
MCAP_FILE="${1:-rosbag2_2025_11_20-02_06_27/rosbag2_2025_11_20-02_06_27_0.mcap}"
OUTPUT_DIR="${2:-data/front_camera_time_range}"
START_TIME="${3:-1763604503.984305344}"
END_TIME="${4:-1763604559.262498097}"

echo "═══════════════════════════════════════════════════════════════"
echo "ЭКСПОРТ СИНХРОНИЗИРОВАННЫХ ПАР ДЛЯ FRONT КАМЕРЫ"
echo "═══════════════════════════════════════════════════════════════"
echo ""
echo "📂 MCAP файл: $MCAP_FILE"
echo "📁 Выходная директория: $OUTPUT_DIR"
echo "⏰ Временной диапазон: $START_TIME - $END_TIME сек"
echo ""

if [ ! -f "$MCAP_FILE" ]; then
    echo "❌ MCAP файл не найден: $MCAP_FILE"
    exit 1
fi

# Проверяем наличие Dockerfile для экспорта
if [ ! -f "$SCRIPT_DIR/Dockerfile.export_synced" ]; then
    echo "❌ Dockerfile.export_synced не найден"
    exit 1
fi

# Собираем Docker образ если нужно
if ! docker images | grep -q "export_synced"; then
    echo "🔨 Сборка Docker образа для экспорта..."
    docker build -f "$SCRIPT_DIR/Dockerfile.export_synced" -t export_synced "$SCRIPT_DIR" || {
        echo "❌ Ошибка сборки Docker образа"
        exit 1
    }
fi

echo "🚀 Запуск экспорта через Docker..."
echo ""

# Проверяем, существует ли MCAP файл
if [ ! -f "$MCAP_FILE" ]; then
    echo "❌ MCAP файл не найден: $MCAP_FILE"
    echo "💡 Попробуйте указать полный путь к файлу"
    exit 1
fi

# Получаем абсолютный путь к MCAP файлу
MCAP_ABS_PATH="$(cd "$(dirname "$MCAP_FILE")" && pwd)/$(basename "$MCAP_FILE")"
MCAP_DIR="$(dirname "$MCAP_ABS_PATH")"
MCAP_NAME="$(basename "$MCAP_ABS_PATH")"

docker run --rm \
    -v "$SCRIPT_DIR:/workspace" \
    -v "$MCAP_DIR:/data" \
    export_synced \
    python3 export_synced_pairs.py \
        --mcap "/data/$MCAP_NAME" \
        --output "$OUTPUT_DIR" \
        --start-time "$START_TIME" \
        --end-time "$END_TIME" \
        --cameras front

if [ $? -eq 0 ]; then
    echo ""
    echo "✅ Экспорт завершен!"
    echo "📁 Результаты в: $OUTPUT_DIR"
    echo ""
    echo "📊 Статистика:"
    ls -1 "$OUTPUT_DIR/lidar"/*.pcd 2>/dev/null | wc -l | xargs echo "   PCD файлов:"
    ls -1 "$OUTPUT_DIR/cam_front"/*.jpg 2>/dev/null | wc -l | xargs echo "   Изображений front:"
else
    echo ""
    echo "❌ Ошибка при экспорте"
    exit 1
fi

