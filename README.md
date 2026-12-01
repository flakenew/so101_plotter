# SO-101 SCARA TopLoad в Gazebo

Модель для ROS 2 Jazzy и Gazebo Harmonic. Пакет лежит в `src/scara_topload_description`. Он содержит URDF с тремя приводами, меши, сцену со столом и листом А4, launch-файл, мост ROS ↔ Gazebo и скрипт обхода контура.

## Запуск в Docker

Если образ `shad-ros2-l04:2026.1` из курса ROS2Yandex уже есть на компьютере, запустите контейнер из корня ветки.

```sh
docker compose up -d
```

Для компьютера без учебного образа соберите окружение из официального образа ROS и укажите имя собранного образа при запуске.

```sh
docker build -t so101-gazebo:jazzy .
SO101_GAZEBO_IMAGE=so101-gazebo:jazzy docker compose up -d
```

Откройте [окно Gazebo](http://localhost:6091/vnc.html?autoconnect=true&resize=scale). Дождитесь появления робота на столе и запустите обход контура А4.

```sh
docker compose exec gazebo bash /opt/so101-run/gazebo.sh \
  ros2 run scara_topload_description plot_demo.py
```

Команда обходит лист с поднятым маркером. Для опускания на контуре добавьте `--pen-down`. Во втором терминале можно посмотреть фактическое положение наконечника.

```sh
docker compose exec gazebo bash /opt/so101-run/gazebo.sh \
  ros2 run tf2_ros tf2_echo world marker_tip
```

Для запуска без графики задайте `GAZEBO_HEADLESS=true` перед `docker compose up -d`. Для остановки выполните `docker compose down`.

## Запуск на Ubuntu 24.04

При установленном ROS 2 Jazzy и настроенном `rosdep` выполните из корня ветки:

```sh
source /opt/ros/jazzy/setup.bash
rosdep install --from-paths src --ignore-src --rosdistro jazzy -r -y
colcon build --packages-select scara_topload_description
source install/setup.bash
ros2 launch scara_topload_description gazebo.launch.py
```

Команды управления и параметры модели описаны в [README пакета](src/scara_topload_description/README.md).
