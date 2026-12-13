# Архитектура дистанционного управления COMAU Rebel-S6 через ROS 2

## Краткий ответ

Отдельной «разновидности ROS 2 для дистанционного управления роботом» нет. Распределённая работа между компьютерами обеспечивается ROS 2 поверх DDS/RMW. Однако DDS только переносит сообщения; он не знает протокол COMAU и не включает сервоприводы. Для управления манипулятором нужны четыре самостоятельных слоя: ROS 2/DDS для обмена, MoveIt 2 или собственный command node для формирования движения, `ros2_control`/`controller_manager` для контроллера и hardware interface, а также проверенная safety-цепь робота.

Для планирования траекторий обычно используют MoveIt 2. В типовой конфигурации MoveIt отправляет `FollowJointTrajectory` action в `JointTrajectoryController`. Сам `JointTrajectoryController` не является драйвером R1C-4: он вызывает command interfaces hardware component. Между ним и контроллером COMAU должен находиться проверенный `hardware_interface::SystemInterface`/adapter с конкретным протоколом R1C-4.

`micro-ROS` не является готовым каналом дистанционного управления промышленным роботом. Это вариант ROS 2-клиента для микроконтроллеров и embedded endpoints. Его можно применять в составе отдельного embedded устройства, но он не заменяет R1C-4 driver, safety PLC, STO или процедуру разрешения движения.

## Режимы, которые можно реально проверить в текущем проекте

| Режим | Что передаётся | Текущий статус |
|---|---|---|
| Simulation | команды из GUI в MuJoCo | Реализован в desktop-приложении |
| Mock ros2_control | state/command interfaces через `mock_components/GenericSystem` | Предусмотрен для integration-теста |
| ROS 2 read-only | `/joint_states` от внешнего узла в GUI | Реализована read-only граница |
| MoveIt 2 + simulation | планирование и выполнение в mock/sim hardware | Концептуально совместимо, готового launch-файла нет |
| R1C-4 telemetry | реальные encoder/diagnostic данные | Протокол и production adapter не предоставлены |
| R1C-4 command | физические команды | Не реализовано и не должно включаться на основании текущих файлов |

## Что означает «дистанционно»

На компьютере оператора могут работать GUI, MoveIt 2 или teleoperation node. На другом компьютере может работать `controller_manager` и hardware adapter. Узлы видят друг друга через DDS/RMW, если совпадают `ROS_DOMAIN_ID`, сетевой интерфейс и совместимые QoS, а firewall и DDS discovery разрешают трафик. Это сетевой обмен, а не safety-разрешение.

Для рабочей системы требуются проверка потерь и задержек, ограничение источников команд, authentication/access control DDS, watchdog, явный режим LOCAL/REMOTE, Servo On, E-stop, STO, fault reset и независимая safety-цепь. Нельзя использовать открытие DDS-портов как замену защитам промышленного контроллера.

## Безопасная последовательность проверки в Windows/Pixi

Команды ниже предназначены только для mock/read-only стенда. Они не подключают реальный R1C-4:

```powershell
pixi install
pixi run ros2-control-check

# На обеих машинах, если выполняется межмашинный DDS-тест:
$env:ROS_DOMAIN_ID = "42"
$env:RMW_IMPLEMENTATION = "rmw_fastrtps_cpp"

# Проверка обнаружения и телеметрии:
pixi run nodes
pixi run topics
ros2 topic echo /joint_states
```

В репозитории сейчас нет готового launch-файла, который поднимает controller manager и загружает mock hardware. Поэтому `pixi run start-stack` из манифеста требует отдельной проверки: заявленная команда ссылается на `ros2/launch/rebel_s6_stack.launch.py`, но такого файла среди текущих ROS-файлов не найдено. Аналогично, комментарий о `r1c4-bridge` в `pixi.toml` описывает будущий узел, но соответствующая production-реализация не предоставлена.

Рекомендуемый первый bring-up: запустить только `joint_state_broadcaster` на `mock_components/GenericSystem`, проверить `/joint_states`, TF, единицы и timestamps, затем подключить RViz/MoveIt 2 к mock-модели. `ForwardCommandController` можно использовать для локальной проверки интерфейса mock hardware, но он не является разрешением на физическое управление.

## Что нужно предоставить до физического управления

Нужны подтверждённые документы и стендовые тесты: протокол и transport R1C-4, формат команд и feedback, mapping joint units, heartbeat/watchdog, controller mode selection, Servo On/Off, E-stop/STO/fault reset, ограничения скорости/момента, реакция на потерю связи и независимая процедура risk assessment. После этого создаётся read-only `SystemInterface`, затем отдельный испытательный command path с аппаратно ограниченными пределами. До завершения этих шагов текущий проект должен оставаться в режимах simulation, mock и ROS 2 read-only.
