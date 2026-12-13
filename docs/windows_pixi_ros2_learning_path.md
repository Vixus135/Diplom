# Исследование ROS 2 на Windows через Pixi

Дата проверки: 11 декабря 2026 г.

## Проверенные источники

- Unitree ROS 2: https://github.com/unitreerobotics/unitree_ros2
- Stepik 214865: https://stepik.org/course/214865/promo
- Stepik 221157: https://stepik.org/course/221157/promo
- ROS 2 Lyrical Windows install: https://docs.ros.org/en/lyrical/Get-Started/Installation/Windows-Install-Binary.html
- ROS 2 Lyrical tutorials: https://docs.ros.org/en/lyrical/Tutorials.html
- ROS 2 middleware: https://docs.ros.org/en/lyrical/Concepts/Intermediate/About-Different-Middleware-Vendors.html
- RoboStack Getting Started: https://robostack.github.io/GettingStarted.html
- RoboStack Humble package matrix: https://robostack.github.io/humble.html
- Pixi ROS 2 tutorial: https://pixi.prefix.dev/latest/tutorials/ros2/
- RoboStack Humble MoveIt package: https://prefix.dev/channels/robostack-humble/packages/ros-humble-moveit
- RoboStack Humble ros2_control package: https://prefix.dev/channels/robostack-humble/packages/ros-humble-ros2-control
- MoveIt 2 getting started: https://moveit.picknik.ai/main/doc/tutorials/getting_started/getting_started.html

## Unitree ROS 2: что можно перенять

Unitree ROS 2 использует DDS как транспорт и Cyclone DDS для связи SDK2 с ROS 2. Репозиторий содержит сообщения, workspace, примеры низкоуровневого и высокоуровневого управления, настройку сетевого интерфейса и команды `ros2 topic list`/`ros2 topic echo`.

Документация Unitree проверена для Ubuntu 20.04/Foxy и Ubuntu 22.04/Humble. Она использует `sudo apt`, Bash-скрипты, `/opt/ros/...`, `ifconfig` и имена Linux-интерфейсов вроде `enp3s0`. Это не Windows/Pixi workflow. На Windows нельзя переносить эти команды буквально.

Полезный архитектурный шаблон Unitree сохраняется: vendor SDK или controller protocol находится ниже ROS 2 nodes, сообщения публикуются через DDS, а команды и состояния проверяются отдельными примерами. Для COMAU таким нижним слоем должен стать подтверждённый R1C-4 adapter. Unitree SDK2, его message packages и CycloneDDS XML не являются драйвером R1C-4.

## Stepik: что именно дают курсы

Курс 214865 — это курс Git/GitHub, а не курс ROS 2. Он полезен для работы с ветками, commit, remote repository, pull request и документацией проекта.

Курс 221157 называется «ROS2 — Введение в робототехнику». В описании заявлены nodes, topics, services, actions, асинхронное управление, Gazebo, URDF/виртуальные модели, сенсоры, локализация и навигация. В начальных требованиях прямо указаны Linux и Python. В описании не заявлены Windows, Pixi или RoboStack, поэтому команды курса нужно адаптировать к Windows/Pixi, а не выполнять через `apt` и `/opt/ros`.

## Прямой Windows/Pixi аналог

Для нового Windows-проекта официальный практический маршрут сейчас выглядит так:

```powershell
# Установить Pixi из официального установщика
# Затем в PowerShell:
pixi init comau_ros2_win -c https://prefix.dev/robostack-humble -c conda-forge
cd comau_ros2_win
pixi add ros-humble-desktop
pixi add ros-dev-tools
pixi install

# Проверка ROS 2
pixi run ros2 run demo_nodes_cpp talker
# В новом PowerShell из той же папки:
pixi run ros2 run demo_nodes_py listener
```

RoboStack рекомендует Pixi для новых установок. Pixi создаёт изолированное окружение проекта и lock-файл. Системные `/opt/ros`, `apt` и ручной `source /opt/ros/.../setup.bash` в этой схеме не используются.

Для собственного ROS 2 package:

```powershell
pixi run ros2 pkg create --build-type ament_python --destination-directory src --node-name my_node my_package
pixi add colcon-common-extensions "setuptools<=58.2.0"
pixi run colcon build --merge-install
pixi run ros2 run my_package my_node
```

На Windows для workspace activation используется `install/setup.bat`, а не `install/setup.bash`. Рекомендуемый шаблон Pixi имеет `[target.win-64.activation] scripts = ["install/setup.bat"]`. В текущем `Diplom/pixi.toml` такого activation-блока пока нет.

## Что доступно для проекта COMAU

RoboStack Humble публикует win-64 варианты пакетов `ros-humble-ros2-control` и `ros-humble-moveit`. Это подтверждено страницами пакетов prefix.dev, поэтому их можно проверять через Pixi на Windows. Фактический набор зависимостей конкретной конфигурации всё равно проверяется командой `pixi install` и lock-файлом.

Минимальный профиль для текущей проверки COMAU должен включать `ros-humble-ros-base`, `ros-humble-xacro`, `ros-humble-robot-state-publisher`, `ros-humble-ros2-control`, `ros-humble-ros2-controllers`, `ros-humble-controller-manager`, `ros-humble-joint-state-broadcaster`, `ros-humble-forward-command-controller` и `colcon-common-extensions`. RViz 2 и MoveIt 2 лучше добавлять отдельными этапами после проверки базового mock stack.

## Lyrical и Humble: как выбрать

ROS 2 Lyrical официально документирует Windows 11 binary installation через Pixi backend. Этот путь устанавливает готовый ROS 2 binary package, после чего применяется `local_setup.bat`. В документации отдельно отмечено, что Windows 11 — поддерживаемая система и что binary package не содержит все ROS packages.

RoboStack Humble — другой путь: ROS packages устанавливаются как conda/Pixi packages внутри проекта. Для текущего `Diplom` это предпочтительный маршрут, потому что `pixi.toml` уже построен вокруг `robostack-humble`, а приложение рассчитывает на единое окружение Python + PyQt5 + ROS 2.

Lyrical имеет более свежую официальную Windows-инструкцию, но переход проекта с Humble на Lyrical нельзя делать автоматически: нужно проверить доступность всех пакетов, совместимость Python, MoveIt 2, ros2_control, PyQt5 и lock-файла. Для текущей работы сохраняется Humble/RoboStack.

## RMW и дистанционная связь

Lyrical перечисляет Fast DDS как default RMW, а также Cyclone DDS, Connext, GurumDDS и Zenoh в зависимости от дистрибутива и пакетов. Для распределённой системы рекомендуется одинаковый ROS 2 distribution и одинаковый RMW на всех узлах. На Windows выбор RMW задаётся переменной окружения, например:

```powershell
$env:ROS_DOMAIN_ID = "42"
$env:RMW_IMPLEMENTATION = "rmw_fastrtps_cpp"
```

Unitree требует Cyclone DDS и настройки конкретного Ethernet-интерфейса. Для COMAU такой выбор нельзя копировать без подтверждённого R1C-4 transport. В текущем проекте сначала достаточно Fast DDS/RoboStack default для mock/read-only теста. Cyclone DDS имеет смысл добавлять только после проверки наличия win-64 пакета и network configuration.

## Рекомендуемый учебный порядок для Vika Wolf

1. Использовать Stepik 214865 только для Git/GitHub workflow проекта.
2. Проходить Stepik 221157 по ROS 2 concepts, но запускать практические примеры через Pixi.
3. Параллельно пройти официальные Lyrical tutorials: CLI, nodes, topics, services, actions, parameters, colcon, packages, URDF, TF2, RViz.
4. Собрать минимальный `demo_nodes` talker/listener на Windows.
5. Создать и собрать простой Python package через `pixi run colcon build`.
6. Проверить mock `ros2_control` и `/joint_states` в проекте COMAU.
7. Подключить MoveIt 2 только к mock/simulation модели.
8. Разрабатывать R1C-4 adapter отдельно и начинать с read-only telemetry.

## Инженерный вывод

Для проекта COMAU наиболее близкий проверенный аналог Unitree ROS 2 на Windows — это не перенос Unitree repository, а связка RoboStack Humble + Pixi + ROS 2 packages + vendor-specific adapter. Unitree даёт пример архитектуры DDS и vendor SDK. RoboStack/Pixi даёт Windows-совместимую установку и сборку. ROS 2 tutorials дают учебную последовательность. MoveIt 2 и ros2_control дают манипуляторный и аппаратный уровни.

В проекте нельзя заявлять готовое физическое дистанционное управление только потому, что на win-64 доступны MoveIt 2 и ros2_control. Для R1C-4 по-прежнему отсутствуют подтверждённый протокол, hardware plugin, safety chain и испытательная процедура.
