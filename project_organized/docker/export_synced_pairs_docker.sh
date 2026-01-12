#!/bin/bash
# Обертка для запуска export_synced_pairs.py в Docker контейнере

set -e

SCRIPT_DIR="$(cd "$(dirname "${BASH_SOURCE[0]}")" && pwd)"
DOCKER_IMAGE="export-synced-pairs:latest"
DOCKERFILE="Dockerfile.export_synced"

# Парсим аргументы
MCAP_FILE=""
OUTPUT_DIR="synced_pairs"
MAX_PAIRS=10
TOLERANCE=0.05
MIN_CAMERAS=2

# Функция для вывода помощи
show_help() {
    cat << EOF
Использование: $0 [OPTIONS]

Экспорт синхронизированных пар LiDAR-камера из MCAP файла через Docker

Обязательные параметры:
  --mcap FILE          Путь к MCAP файлу

Опциональные параметры:
  --output DIR         Выходная директория (по умолчанию: synced_pairs)
  --max-pairs N        Максимальное количество пар (по умолчанию: 10)
  --tolerance SEC      Допуск синхронизации в секундах (по умолчанию: 0.05)
  --min-cameras N      Минимальное количество камер (по умолчанию: 2)
  --build              Пересобрать Docker образ
  --help               Показать эту справку

Примеры:
  $0 --mcap rosbag2_2025_11_20-02_06_27/rosbag2_2025_11_20-02_06_27_0.mcap
  $0 --mcap file.mcap --output my_pairs --max-pairs 5
EOF
}

# Парсим аргументы
BUILD_IMAGE=false
while [[ $# -gt 0 ]]; do
    case $1 in
        --mcap)
            MCAP_FILE="$2"
            shift 2
            ;;
        --output)
            OUTPUT_DIR="$2"
            shift 2
            ;;
        --max-pairs)
            MAX_PAIRS="$2"
            shift 2
            ;;
        --tolerance)
            TOLERANCE="$2"
            shift 2
            ;;
        --min-cameras)
            MIN_CAMERAS="$2"
            shift 2
            ;;
        --build)
            BUILD_IMAGE=true
            shift
            ;;
        --help|-h)
            show_help
            exit 0
            ;;
        *)
            echo "❌ Неизвестный параметр: $1"
            show_help
            exit 1
            ;;
    esac
done

# Проверяем обязательные параметры
if [ -z "$MCAP_FILE" ]; then
    echo "❌ Ошибка: не указан MCAP файл (--mcap)"
    echo ""
    show_help
    exit 1
fi

# Проверяем существование MCAP файла
MCAP_PATH="$SCRIPT_DIR/$MCAP_FILE"
if [ ! -f "$MCAP_PATH" ]; then
    echo "❌ MCAP файл не найден: $MCAP_PATH"
    exit 1
fi

# Проверяем существование Dockerfile
DOCKERFILE_PATH="$SCRIPT_DIR/$DOCKERFILE"
if [ ! -f "$DOCKERFILE_PATH" ]; then
    echo "❌ Dockerfile не найден: $DOCKERFILE_PATH"
    exit 1
fi

echo "═══════════════════════════════════════════════════════════════"
echo "ЭКСПОРТ СИНХРОНИЗИРОВАННЫХ ПАР LIDAR-КАМЕРА (DOCKER)"
echo "═══════════════════════════════════════════════════════════════"
echo ""

# Собираем Docker образ, если нужно
if [ "$BUILD_IMAGE" = true ] || ! docker image inspect "$DOCKER_IMAGE" >/dev/null 2>&1; then
    echo "🔨 Сборка Docker образа..."
    docker build -f "$DOCKERFILE_PATH" -t "$DOCKER_IMAGE" "$SCRIPT_DIR"
    echo "✅ Docker образ собран"
    echo ""
fi

# Создаем выходную директорию
OUTPUT_PATH="$SCRIPT_DIR/$OUTPUT_DIR"
mkdir -p "$OUTPUT_PATH"

echo "📦 Запуск в Docker контейнере..."
echo "   MCAP файл: $MCAP_FILE"
echo "   Выходная директория: $OUTPUT_DIR"
echo "   Максимум пар: $MAX_PAIRS"
echo "   Допуск: ${TOLERANCE} сек (${TOLERANCE}000 мс)"
echo "   Минимум камер: $MIN_CAMERAS"
echo ""

# Запускаем контейнер
# Монтируем всю директорию проекта, чтобы были доступны все файлы
docker run --rm \
    -v "$SCRIPT_DIR:/workspace" \
    -w /workspace \
    -e PYTHONUNBUFFERED=1 \
    "$DOCKER_IMAGE" \
    --mcap "$MCAP_FILE" \
    --output "$OUTPUT_DIR" \
    --max-pairs "$MAX_PAIRS" \
    --tolerance "$TOLERANCE" \
    --min-cameras "$MIN_CAMERAS"

EXIT_CODE=$?

if [ $EXIT_CODE -eq 0 ]; then
    echo ""
    echo "✅ Экспорт завершен успешно!"
    echo "   Результаты сохранены в: $OUTPUT_PATH"
    echo ""
    echo "📁 Структура директорий:"
    echo "   $OUTPUT_PATH/"
    echo "   ├── lidar/       # PCD файлы"
    echo "   ├── cam_front/   # Изображения передней камеры"
    echo "   ├── cam_left/    # Изображения левой камеры"
    echo "   └── cam_right/   # Изображения правой камеры"
else
    echo ""
    echo "❌ Ошибка при экспорте (код выхода: $EXIT_CODE)"
    exit $EXIT_CODE
fi

