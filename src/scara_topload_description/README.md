# URDF SCARA TopLoad

URDF соответствует сборке со штатным основанием SO‑101, сервоподъёмом и цельным держателем с загрузкой сверху. Основной файл — `urdf/robot.urdf`. В модели три управляемых сустава: `shoulder_pan`, `elbow_pan` и `pen_lift`. Последний поднимает весь держатель на угол до 22°. Меши заданы в метрах, углы — в радианах. Нули суставов соответствуют сборочной позе Fusion с наконечником в центре листа. Система координат `marker_tip` обозначает кончик номинального маркера Ø14 мм.

В URDF используются визуальные меши из STEP и упрощённые выпуклые коллизионные оболочки. Массы и тензоры инерции рассчитаны по CAD с оценочными массами приводов и эффективной плотностью печати. Проверка физических посадок и междетальных коллизий выполнена отдельно на CAD‑модели.

## Gazebo Harmonic и ROS 2 Jazzy

В рабочем пространстве ROS 2 поместите пакет в папку `src` и выполните:

```sh
source /opt/ros/jazzy/setup.bash
rosdep install --from-paths src --ignore-src -r -y
colcon build --packages-select scara_topload_description
source install/setup.bash
ros2 launch scara_topload_description gazebo.launch.py
```

Для запуска сервера без графического окна используйте `headless:=true`. Примеры для второго терминала:

```sh
ros2 run scara_topload_description plot_demo.py
ros2 run tf2_ros tf2_echo world marker_tip
ros2 topic pub --once /scara_topload/pen_lift/cmd_pos std_msgs/msg/Float64 '{data: 0.3839724354}'
```

Команда демонстрации обходит А4 с поднятым наконечником. Флаг `--pen-down` опускает маркер на контуре. Контроллеры настроены для виртуального движения. [Загрузка URDF в Gazebo Harmonic](https://gazebosim.org/docs/harmonic/spawn_urdf/) · [Контроллер положения](https://gazebosim.org/api/sim/8/classgz_1_1sim_1_1systems_1_1JointPositionController.html)

## Проверка

В MuJoCo 4.0.1 загружены 22 меша и три подвижных сустава. Проверены 2 430 точек на двух контурах и 45 положений подъёма наконечника. При полном подъёме от центра листа кончик находится примерно на высоте 17,15 мм. Отчёт — `verification.json`. Проверка относится к кинематике URDF. Исполнение launch в Gazebo требует установленного окружения ROS 2 и Gazebo.

`tools/generate_urdf.py` принимает путь к нейтральному STEP и пересобирает пакет. Нужны Python 3.11, NumPy, SciPy и `cadquery-ocp-novtk==8.0.1.1.0`. `tools/verify_urdf.py` требует NumPy и `mujoco==4.0.1`.
