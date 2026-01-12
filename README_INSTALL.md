# Установка проекта калибровки LiDAR-Камера

## Требования

- **Docker** (должен быть установлен и запущен)
- **Git** (для автоматического клонирования исходного кода, если не включен в архив)

## Установка (3 шага)

### Шаг 1: Распаковать архив

```bash
unzip lidar_camera_calibration_project.zip
cd lidar_camera_calibration_project
```

### Шаг 2: Запустить автоматическую установку

```bash
chmod +x setup.sh
./setup.sh
```

Скрипт автоматически:
- ✅ Проверит наличие Docker
- ✅ Скачает исходный код livox_camera_calib (если отсутствует)
- ✅ Соберет Docker образ `mlcc_calib:latest` (~10-20 минут)

**Время установки:** 10-20 минут (в основном сборка Docker образа)

### Шаг 3: Готово!

После успешной установки вы можете использовать проект для калибровки.

## Быстрый старт

### Запуск Python скриптов

После установки для запуска Python скриптов используйте:

```bash
docker run --rm --entrypoint /bin/bash \
    -v $(pwd):/workspace -w /workspace mlcc_calib:latest \
    -c "python3 project_organized/scripts/СКРИПТ.py [параметры]"
```

### Упрощение команд (создание алиаса)

Для удобства можно создать алиас в `~/.bashrc`:

```bash
alias run-python='docker run --rm --entrypoint /bin/bash -v $(pwd):/workspace -w /workspace mlcc_calib:latest -c'
```

Тогда команды упрощаются:

```bash
run-python "python3 project_organized/scripts/print_extrinsic_matrix.py"
run-python "python3 project_organized/scripts/read_tf_static.py"
```

## Документация

Подробные инструкции по использованию:

- **`project_organized/Методичка_калибровки.md`** - полная методичка по калибровке
- **`project_organized/Входные_данные.md`** - описание входных данных
- **`project_organized/Отчет_результаты.md`** - результаты калибровки

## Решение проблем

### Проблема: "docker: command not found"
**Решение:** Установите Docker: https://docs.docker.com/get-docker/

### Проблема: "permission denied" при запуске docker
**Решение:** 
```bash
sudo usermod -aG docker $USER
newgrp docker
```

### Проблема: "git: command not found"
**Решение:** 
```bash
sudo apt-get update
sudo apt-get install git
```

### Проблема: Скрипты не находят файлы
**Решение:** 
- Убедитесь, что запускаете команды из корневой директории проекта
- Проверьте пути к файлам (они должны быть относительно корня проекта)







