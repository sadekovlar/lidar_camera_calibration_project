# lidar_camera_calib
**lidar_camera_calib** is a robust, high accuracy extrinsic calibration tool between high resolution LiDAR (e.g. Livox) and camera in targetless environment. Our algorithm can run in both indoor and outdoor scenes, and only requires edge information in the scene. If the scene is suitable, we can achieve pixel-level accuracy similar to or even beyond the target based method.
<div align="center">
    <img src="pics/color_cloud.png" width = 100% >
    <font color=#a0a0a0 size=2>An example of a outdoor calibration scenario. We color the point cloud with the calibrated extrinsic and compare with actual image. A and C are locally enlarged
views of the point cloud. B and D are parts of the camera image
corresponding to point cloud in A and C.</font>
</div>

## Info
New features:
1. Support muti-scenes calibration (more accurate and robust)

## Related paper
Related paper available on arxiv:  
[Pixel-level Extrinsic Self Calibration of High Resolution LiDAR and Camera in Targetless Environments](http://arxiv.org/abs/2103.01627)
## Related video
Related video: https://youtu.be/e6Vkkasc4JI

## 1. Prerequisites
### 1.1 **Ubuntu** and **ROS**
Ubuntu 64-bit 16.04 or 18.04.
ROS Kinetic or Melodic. [ROS Installation](http://wiki.ros.org/ROS/Installation) and its additional ROS pacakge:

```
    sudo apt-get install ros-XXX-cv-bridge ros-xxx-pcl-conversions
```

### 1.2 **Eigen**
Follow [Eigen Installation](http://eigen.tuxfamily.org/index.php?title=Main_Page)

### 1.3 **Ceres Solver**
Follow [Ceres Installation](http://ceres-solver.org/installation.html).

### 1.4 **PCL**
Follow [PCL Installation](http://www.pointclouds.org/downloads/linux.html). (Our code is tested with PCL1.7)

## 2. Build
Clone the repository and catkin_make:

```
cd ~/catkin_ws/src
git clone https://github.com/hku-mars/livox_camera_calib.git
cd ../
catkin_make
source ~/catkin_ws/devel/setup.bash
```

## 3. Run our example
The exmaple dataset can be download from [**OneDrive**](https://connecthkuhk-my.sharepoint.com/:f:/g/personal/ycj1_connect_hku_hk/EuZs1x2RHbxFikjsvt9qf80BD8Wjj05ZhVGRgzfzLCQUCQ?e=un8r1y) and [**BaiduNetDisk(百度网盘)**](https://pan.baidu.com/s/1oz3unqsmDnFvBExY5fiBJQ?pwd=i964)
### 3.1 Single scene calibration
Download [Our pcd and iamge file](https://connecthkuhk-my.sharepoint.com/:f:/g/personal/ycj1_connect_hku_hk/EsPKJ-If659EkzSgApVmGToBLQdxo61p6SG8EEruR6C9Hw?e=beoUXX) to your local path, and then change the file path in **calib.yaml** to your data path. Then directly run
```
roslaunch livox_camera_calib calib.launch
```
You will get the following result. (Sensor suite: Livox Avia + Realsense-D435i)
<div align="center">
    <img src="pics/single_calib_case.png" width = 100% >
    <font color=#a0a0a0 size=2>An example of single scene calibration.</font>
</div>

### 3.2 Multi scenes calibration
Download [Our pcd and iamge file](https://connecthkuhk-my.sharepoint.com/:f:/g/personal/ycj1_connect_hku_hk/Ej5-eYv9pJdLj4cOe-qhvO8BaSxFJ0HZU-2savbqHkzvKQ?e=PMjqY6) to your local path, and then change the file path in **multi_calib.yaml** to your data path. Then directly run
```
roslaunch livox_camera_calib multi_calib.launch
```
The projected images obtained by initial extrinsic parameters. (Sensor Suite: Livox Horizon + MVS camera)
<div align="center">
    <img src="pics/initial_extrinsic.png" width = 100% >
    <font color=#a0a0a0 size=2>An example of multi scenes calibration. The projected image obtained by theinitial extrinsic parameters</font>
</div>
Rough calibration is used to deal with the bad extrinsic.
<div align="center">
    <img src="pics/after_rough_calib.png" width = 100% >
    <font color=#a0a0a0 size=2>The projected image obtained by the extrinsic parameters after rough calibration</font>
</div>
Then we finally get a fine extrinsic after final optimization.
<div align="center">
    <img src="pics/fine_extrinsic.png" width = 100% >
    <font color=#a0a0a0 size=2>The projected image obtained by the extrinsic parameters after fine calibration</font>
</div>

## 4. Run on your own sensor set
### 4.1 Record data
Record the point cloud to pcd files and record image files.
### 4.2 Modify the **calib.yaml**
Change the data path to your local data path.  
Provide the instrinsic matrix and distor coeffs for your camera.

### 4.3 Use multi scenes calibration
Change the params in **multi_calib.yaml**, name the image file and pcd file from 0 to (data_num-1).

## 5. Лучшие настройки targetless калибровки 2025

### 5.1 Оптимальные параметры для точности 2-5 см, <0.3°

Для достижения высокой точности без использования шахматной доски используйте конфигурационный файл `config/targetless_best.yaml`:

```bash
./calibrate_targetless.sh config/targetless_best.yaml
```

**Ключевые параметры оптимизации:**
- `max_iter: 200` - увеличенное количество итераций для лучшей сходимости
- `edge_threshold: 25` - порог для отбора краев (пиксели)
- `intensity_threshold: 8` - порог интенсивности (для Mid-40 можно 5)
- `min_distance: 1.5` / `max_distance: 70.0` - диапазон дистанций (метры)
- `weight_intensity: 2.0` - повышенный вес интенсивности (Livox дает стабильную интенсивность)
- `use_plane_constraint: true` - использование ограничений плоскостей

### 5.2 Рекомендации по сбору данных

**Требования к сцене:**
1. **Только поступательное движение** - минимум 15+ метров прямолинейного движения
2. **Городские сцены** - предпочтительны сцены с вертикальными краями (здания, столбы, заборы)
3. **Хорошее освещение** - достаточное для четкого выделения краев на изображении
4. **Синхронизация** - точная синхронизация изображений и облаков точек (разница < 10 мс)

**Структура данных:**
```
data/
├── calib/
│   ├── image/
│   │   ├── frame_001.png
│   │   ├── frame_002.png
│   │   └── ...
│   └── pcd/
│       ├── frame_001.pcd
│       ├── frame_002.pcd
│       └── ...
```

### 5.3 Двухэтапная калибровка

Скрипт `calibrate_targetless.sh` автоматически выполняет два этапа:

1. **Грубая калибровка** - первичная оценка экстринсиков
2. **Точная калибровка (refine)** - уточнение с использованием результата первого этапа как начального приближения

**Использование в Docker (рекомендуется):**
```bash
# Из хоста - автоматически найдет контейнер
./calibrate_targetless_docker.sh config/targetless_best.yaml

# Или внутри контейнера
docker exec <container> bash
cd /workspace/catkin_ws/src/livox_camera_calib
./calibrate_targetless.sh config/targetless_best.yaml
```

**Использование локально:**
```bash
cd ~/catkin_ws/src/livox_camera_calib
./calibrate_targetless.sh config/targetless_best.yaml
```

Скрипт автоматически:
- Запускает первый этап калибровки
- Сохраняет результат в `extrinsic_refined.yaml`
- Обновляет начальную матрицу в config файле
- Запускает второй этап (refine) с улучшенной начальной матрицей

### 5.4 Поддержка k3 в дисторсии

Код теперь полностью поддерживает все 5 коэффициентов дисторсии (k1, k2, p1, p2, k3). Это критично для точности на краях изображения. Убедитесь, что в `calib.yaml` указаны все 5 коэффициентов:

```yaml
dist_coeffs:
  - k1
  - k2
  - p1
  - p2
  - k3
```

### 5.5 Ожидаемые результаты

При правильной настройке и качественных данных ожидаемая точность:
- **Точность позиции:** 2-5 см
- **Точность ориентации:** < 0.3°
- **Время калибровки:** 5-15 минут (зависит от размера данных)

### 5.6 Устранение проблем

**Проблема:** Точность хуже 10 см
- Проверьте качество синхронизации данных
- Убедитесь, что сцена содержит достаточно вертикальных краев
- Попробуйте увеличить `max_iter` до 300
- Проверьте правильность параметров камеры (особенно k3)

**Проблема:** Мало точек попадает в поле зрения
- Проверьте начальную матрицу экстринсиков
- Убедитесь, что лидар и камера имеют перекрывающееся поле зрения
- Проверьте диапазон дистанций (`min_distance`, `max_distance`)

**Проблема:** Калибровка не сходится
- Улучшите начальную оценку экстринсиков (измерения или CAD)
- Увеличьте `edge_threshold` до 30-35
- Проверьте качество данных (нет ли артефактов в облаках точек)
