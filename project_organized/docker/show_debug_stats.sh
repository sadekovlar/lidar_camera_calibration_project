#!/bin/bash
# Быстрый просмотр статистики из вывода калибровки

echo "═══════════════════════════════════════════════════════════════"
echo "ПОИСК СТАТИСТИКИ [DEBUG] В ЛОГАХ"
echo "═══════════════════════════════════════════════════════════════"
echo ""

# Ищем во всех возможных местах
FOUND=0

# 1. В calib.log
if [ -f "calib.log" ] && [ -s "calib.log" ]; then
    echo "📄 Найден calib.log:"
    grep -E "\[DEBUG\].*(Points|Projected|bounds|range)" calib.log | head -20
    echo ""
    FOUND=1
fi

# 2. В последних выводах Docker
CONTAINER_ID=$(docker ps --format "{{.ID}}" | head -1)
if [ -n "$CONTAINER_ID" ]; then
    echo "🐳 Проверка контейнера $CONTAINER_ID:"
    docker exec "$CONTAINER_ID" bash -c "
        if [ -f /tmp/roscore.log ]; then
            echo 'Лог roscore:'
            tail -50 /tmp/roscore.log | grep -E '\[DEBUG\]' || echo 'Нет [DEBUG] в roscore.log'
        fi
    " 2>/dev/null
    echo ""
fi

if [ $FOUND -eq 0 ]; then
    echo "⚠️  Статистика [DEBUG] не найдена в логах."
    echo ""
    echo "Для получения статистики:"
    echo "1. Запустите калибровку:"
    echo "   ./run_calib_with_logs.sh"
    echo ""
    echo "2. Или если калибровка уже запущена, посмотрите вывод"
    echo "   в терминале на наличие строк с [DEBUG]"
    echo ""
    echo "Ожидаемые строки:"
    echo "  [DEBUG] Total points in cloud: <число>"
    echo "  [DEBUG] Points after depth filter: <число>"
    echo "  [DEBUG] Points in bounds: <число>"
    echo "  [DEBUG] Points out of bounds: <число>"
    echo "  [DEBUG] Projected X range: [min, max]"
    echo "  [DEBUG] Projected Y range: [min, max]"
fi

echo ""
echo "═══════════════════════════════════════════════════════════════"

