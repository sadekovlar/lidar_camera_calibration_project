# Docker скрипты для калибровки Лидар-Камера

Эта папка содержит все Docker-скрипты, используемые в проекте для работы с контейнеризованным окружением калибровки.

## 📋 Содержимое

### Dockerfile
- **`Dockerfile.export_synced`** — Dockerfile для экспорта синхронизированных пар изображений и облаков точек из MCAP файлов

### Скрипты калибровки

#### Основные скрипты калибровки:
- **`calib_single_scene.sh`** — калибровка на одной сцене
- **`calib_multi_scene.sh`** — калибровка на нескольких сценах (более точная)
- **`calib_indoor_scene.sh`** — калибровка для внутренних сцен

#### Подготовка данных:
- **`prepare_all_cameras_calib.sh`** — подготовка данных для всех камер
- **`prepare_and_project_with_calib.sh`** — подготовка и проекция с калибровкой

#### Экспорт данных из MCAP:
- **`export_synced_pairs_docker.sh`** — экспорт синхронизированных пар (использует Dockerfile.export_synced)
- **`export_front_camera_time_range.sh`** — экспорт данных передней камеры за временной диапазон
- **`export_left_camera_time_range.sh`** — экспорт данных левой камеры за временной диапазон
- **`export_right_camera_time_range.sh`** — экспорт данных правой камеры за временной диапазон

#### Тестирование и визуализация:
- **`run_test_variants.sh`** — запуск тестирования вариантов матрицы экстринсики
- **`regenerate_images.sh`** — регенерация изображений проекции
- **`regenerate_visualization.sh`** — регенерация визуализаций
- **`rebuild_and_run_calib.sh`** — пересборка и запуск калибровки
- **`show_debug_stats.sh`** — отображение статистики для отладки

#### Вспомогательные:
- **`find_chessboard_docker.sh`** — поиск шахматной доски в Docker контейнере

---

## 🐳 Используемые Docker образы

### Основной образ для калибровки:
- **`mlcc_calib:latest`** — образ с ROS и библиотеками для калибровки
  - Основа: `osrf/ros:noetic-desktop-full` или `osrf/ros:humble-desktop-full`
  - Включает: OpenCV, PCL, Ceres Solver, Eigen

### Образ для экспорта данных:
- **`export_synced:latest`** — образ для экспорта синхронизированных пар
  - Основа: `osrf/ros:humble-desktop-full`
  - Включает: rosbags, mcap, mcap-ros2-support

---

## 📖 Использование

### Пример 1: Калибровка на нескольких сценах
```bash
cd /home/slashhy/scripts/setting_up_lidar
./docker/calib_multi_scene.sh 5  # 5 сцен
```

### Пример 2: Экспорт синхронизированных пар
```bash
cd /home/slashhy/scripts/setting_up_lidar
./docker/export_synced_pairs_docker.sh
```

### Пример 3: Тестирование вариантов матрицы
```bash
cd /home/slashhy/scripts/setting_up_lidar
./docker/run_test_variants.sh
```

### Пример 4: Регенерация изображений
```bash
cd /home/slashhy/scripts/setting_up_lidar
./docker/regenerate_images.sh
```

---

## 🔧 Типичная команда Docker

Большинство скриптов используют следующую структуру:

```bash
docker run --rm --entrypoint /bin/bash \
    -v $(pwd):/workspace \
    -w /workspace \
    mlcc_calib:latest \
    -c "python3 script.py"
```

**Параметры:**
- `--rm` — автоматически удаляет контейнер после завершения
- `-v $(pwd):/workspace` — монтирует текущую директорию в `/workspace`
- `-w /workspace` — устанавливает рабочую директорию
- `mlcc_calib:latest` — используемый образ

---

## 📝 Примечания

1. **Права доступа:** Некоторые скрипты могут требовать прав root для работы с Docker
2. **Пути:** Все скрипты предполагают запуск из корневой директории проекта
3. **Зависимости:** Убедитесь, что Docker образы собраны перед использованием:
   ```bash
   docker build -t mlcc_calib:latest .
   ```

---

## 🔗 Связанные файлы

- Основные скрипты калибровки находятся в `../scripts/`
- Результаты калибровки сохраняются в `../final/results/`
- Конфигурационные файлы: `optimized_extrinsic_matrix.yaml`








