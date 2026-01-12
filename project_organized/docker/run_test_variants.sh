#!/bin/bash
# Скрипт для запуска тестирования вариантов матрицы экстринсики

docker run --rm --entrypoint /bin/bash \
    -v $(pwd):/workspace \
    -w /workspace \
    mlcc_calib:latest \
    -c "python3 test_extrinsic_variants.py \"\$@\""
