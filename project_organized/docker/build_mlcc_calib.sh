#!/bin/bash
# Скрипт для сборки Docker образа mlcc_calib на другом компьютере

set -e

SCRIPT_DIR="$(cd "$(dirname "${BASH_SOURCE[0]}")" && pwd)"
PROJECT_ROOT="$(cd "$SCRIPT_DIR/../.." && pwd)"

echo "═══════════════════════════════════════════════════════════════"
echo "СБОРКА DOCKER ОБРАЗА mlcc_calib:latest"
echo "═══════════════════════════════════════════════════════════════"
echo ""

# Проверяем наличие Dockerfile
DOCKERFILE="$SCRIPT_DIR/Dockerfile.mlcc_calib"
if [ ! -f "$DOCKERFILE" ]; then
    echo "❌ Dockerfile не найден: $DOCKERFILE"
    exit 1
fi

echo "📋 Параметры сборки:"
echo "   Dockerfile: $DOCKERFILE"
echo "   Образ: mlcc_calib:latest"
echo "   Контекст: $PROJECT_ROOT"
echo ""

# Собираем образ
echo "🔨 Начало сборки образа..."
echo "   Это может занять 10-20 минут..."
echo ""

cd "$PROJECT_ROOT"

docker build \
    -f "$DOCKERFILE" \
    -t mlcc_calib:latest \
    "$PROJECT_ROOT"

if [ $? -eq 0 ]; then
    echo ""
    echo "═══════════════════════════════════════════════════════════════"
    echo "✅ Образ успешно собран: mlcc_calib:latest"
    echo "═══════════════════════════════════════════════════════════════"
    echo ""
    echo "Проверка образа:"
    docker images | grep mlcc_calib
    echo ""
    echo "Теперь можно использовать образ для запуска скриптов:"
    echo "  docker run --rm --entrypoint /bin/bash \\"
    echo "      -v \$(pwd):/workspace -w /workspace mlcc_calib:latest \\"
    echo "      -c \"python3 project_organized/scripts/test_optimized_extrinsic.py ...\""
else
    echo ""
    echo "❌ Ошибка при сборке образа!"
    exit 1
fi







