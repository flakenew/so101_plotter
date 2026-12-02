# SO-101 Marker

SCARA TopLoad на основании SO-101 рисует маркером Ø14 мм на листе А4. Сборка PrintReady используется в обеих симуляциях.

- [Финальная STEP-сборка](SCARA-A4-50-TopLoad-PrintReady/SCARA-A4-50-TopLoad-PrintReady.step) · [Fusion, STL и 3MF](SCARA-A4-50-TopLoad-PrintReady/README.md)
- [Кинематика и результаты проверки](KINEMATICS.md) · [Отчёт MuJoCo](trajectories/verification.json)
- [Модель Gazebo](src/scara_topload_description/README.md) · [Модель MuJoCo](mujoco/robot.xml)

## Запуск в Docker

Из корня репозитория запустите оба симулятора.

```sh
docker compose up -d
```

Для запуска используются установленные учебные образы `shad-ros2-l04:2026.1` и `so101-desktop:latest`. При старте Gazebo `colcon` собирает пакет робота. Модели и скрипты подключаются из репозитория.

| Симулятор | Окно в браузере | Что откроется |
| --- | --- | --- |
| Gazebo | [Открыть Gazebo](http://localhost:6091/vnc.html?autoconnect=true&resize=scale) | Модель SCARA TopLoad на столе с листом А4 |
| MuJoCo | [Открыть MuJoCo](http://localhost:6092/vnc.html?autoconnect=true&resize=scale) | Рисование контура с отступом 1 мм от края А4, вид сверху |

Можно запустить один сервис, например `docker compose up -d gazebo`. Посмотреть журнал запуска можно командой `docker compose logs -f gazebo mujoco`.

### Gazebo

Дождитесь появления робота в окне Gazebo и запустите обход контура А4 с поднятым маркером.

```sh
docker compose exec gazebo bash /opt/so101-run/gazebo.sh \
  ros2 run scara_topload_description plot_demo.py
```

Добавьте `--pen-down` после `plot_demo.py`, чтобы опустить маркер на контуре. Положение наконечника относительно основания можно смотреть во втором терминале:

```sh
docker compose exec gazebo bash /opt/so101-run/gazebo.sh \
  ros2 run tf2_ros tf2_echo world marker_tip
```

Для запуска Gazebo без графики используйте `GAZEBO_HEADLESS=true docker compose up -d gazebo`. Для возврата к графическому режиму выполните `docker compose up -d gazebo`.

### MuJoCo

Демонстрация начинается при запуске. Если браузер открыт после завершения рисования, перезапустите демонстрацию командой `docker compose restart mujoco`. Повторно откройте страницу, если noVNC не переподключился.

Чтобы выбрать другую траекторию, задайте `SO101_MUJOCO_TRAJECTORY`.

```sh
SO101_MUJOCO_TRAJECTORY=square docker compose up -d mujoco
```

Доступны `outline-inset` (по умолчанию), `outline` (точный контур А4), `grid`, `square`, `triangle` и `primitives` (отрезок и окружность).

Для проверки траекторий без окна запустите в Python-окружении с `mujoco==4.0.1`.

```sh
python mujoco/verify_trajectories.py
```

Готовый [отчёт MuJoCo](trajectories/verification.json) содержит измеренные координаты всех 35 точек, ошибки, выходы за границы листа, положения суставов относительно пределов и контакты. [Описание траекторий и критерий достижения](trajectories/README.md).

### Остановка

```sh
docker compose down
```

### Сборка образов

Если учебных образов нет, соберите свои из Dockerfile. Потребуется доступ к реестру Docker и репозиториям пакетов Ubuntu, ROS и PyPI.

```sh
docker build -t so101-marker-gazebo:jazzy .
docker build -t so101-marker-mujoco:4.0.1 -f Dockerfile.mujoco .
SO101_GAZEBO_IMAGE=so101-marker-gazebo:jazzy SO101_MUJOCO_IMAGE=so101-marker-mujoco:4.0.1 docker compose up -d
```
