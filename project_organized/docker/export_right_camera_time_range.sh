#!/bin/bash
# Экспорт синхронизированных пар для Right камеры из заданного временного диапазона

set +e

SCRIPT_DIR="$(cd "$(dirname "${BASH_SOURCE[0]}")" && pwd)"
MCAP_FILE="${1:-rosbag2_2025_11_20-02_06_27/rosbag2_2025_11_20-02_06_27_0.mcap}"
OUTPUT_DIR="${2:-data/right_camera_time_range}"

# Временной диапазон
START_TIME=1763604503.984305344
END_TIME=1763604559.262498097

# Параметры экспорта
MAX_PAIRS=30
TOLERANCE=0.05
MIN_CAMERAS=1  # Только right камера

echo "═══════════════════════════════════════════════════════════════"
echo "ЭКСПОРТ СИНХРОНИЗИРОВАННЫХ ПАР ДЛЯ RIGHT КАМЕРЫ"
echo "═══════════════════════════════════════════════════════════════"
echo ""
echo "📂 MCAP файл: $MCAP_FILE"
echo "📁 Выходная директория: $OUTPUT_DIR"
echo "🕐 Временной диапазон: $START_TIME - $END_TIME сек"
echo "🎯 Количество пар: $MAX_PAIRS"
echo "📷 Камера: right"
echo ""

# Проверяем наличие MCAP файла
if [ ! -f "$MCAP_FILE" ]; then
    echo "❌ MCAP файл не найден: $MCAP_FILE"
    exit 1
fi

# Запускаем экспорт через Docker (если нужно)
if command -v docker &> /dev/null; then
    echo "🐳 Запуск через Docker..."
    docker run --rm --entrypoint="" \
        -v "$SCRIPT_DIR:/workspace" \
        -w /workspace \
        export-synced-pairs:latest \
        bash -c "python3 export_synced_pairs.py \
            --mcap '$MCAP_FILE' \
            --output '$OUTPUT_DIR' \
            --max-pairs $MAX_PAIRS \
            --tolerance $TOLERANCE \
            --min-cameras $MIN_CAMERAS \
            --start-time $START_TIME \
            --end-time $END_TIME \
            --cameras right"
else
    echo "💻 Запуск напрямую..."
    python3 "$SCRIPT_DIR/export_synced_pairs.py" \
        --mcap "$MCAP_FILE" \
        --output "$OUTPUT_DIR" \
        --max-pairs $MAX_PAIRS \
        --tolerance $TOLERANCE \
        --min-cameras $MIN_CAMERAS \
        --start-time $START_TIME \
        --end-time $END_TIME \
        --cameras right
fi

echo ""
echo "✅ Экспорт завершен!"
echo "📁 Результаты в: $OUTPUT_DIR"
echo ""



