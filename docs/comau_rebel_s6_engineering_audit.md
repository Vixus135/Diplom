# Инженерный аудит цифрового двойника COMAU Rebel-S6-0.75

**Дата аудита:** 11 декабря 2026 г.  
**Источники:** репозиторий `Vixus135/Diplom`, файл `pril.py`, и приложенный архив `comau_rebel_s6_ros2_bundle.zip`.

Главной проблемой проекта сейчас является смешение трёх разных режимов в одном интерфейсе: демонстрационной симуляции, приблизительной модели MuJoCo и read-only ROS 2-телеметрии. Для оператора они выглядят как единая система, хотя данные имеют разное происхождение и разную достоверность. До подключения к реальному R1C-4 нужно явно разделить эти режимы, убрать фиктивные значения из диагностических экранов и привести одну каноническую кинематическую модель к URDF, MJCF и 3D-визуализации.

## Что фактически находится в материалах

В архиве есть ROS 2 starter bundle:

- `comau_rebel_description/urdf/rebel_s6.urdf.xacro`;
- `meshes/base.stl`, `link1.stl`, `link2.stl`, `link3-4.stl`, а также файлы с именами `link3-4 min.stl` и `link3-4max.stl`;
- `config/motor_parameters.yaml` с токами, моментами двигателя, `K_t`, тепловыми постоянными времени и предельной температурой обмотки;
- read-only сообщения ROS 2 `MotorDiagnostics.msg` и `RobotTelemetry.msg`;
- `r1c4_telemetry_node.py`, который публикует подготовленный JSON-снимок раз в секунду;
- шаблон PDL2, прямо помеченный как спецификация полей, а не гарантированно исполняемая программа;
- один unit test для преобразования единиц `JOINTPOS`.

В репозитории дополнительно находятся:

- `public/models/rebel_s6/rebel_s6.urdf`;
- `public/models/rebel_s6/rebel_s6.xml`;
- `public/models/rebel_s6/meshes/`;
- `pril.py`.

`pril.py` синтаксически компилируется. ROS 2/Xacro-проверка в текущем окружении не выполнена: команды `xacro` и `check_urdf` в окружении отсутствуют. В архиве нет аппаратного протокола R1C-4, подтверждённого формата TCP/Industrial Ethernet, реальных архивов токов и температур, паспортов редукторов, инерционных тензоров CAD или измерительного протокола положения оси Z.

## 1. Аудит интерфейса глазами оператора

### Что полезно оставить

**Пульт R1C-4** содержит правильный набор базовых операторских действий для стенда: выбор режима, JOG по четырём осям, START, HOLD, E-STOP/RESET, отображение `ARM_POS/ARM_JNTP`, I/O, аварий и журнала. Это хорошая основа для рабочего экрана.

**Обзор 3D** полезен для контроля положения и проверки траектории, но только после синхронизации его координат с URDF/MJCF. Сейчас он не является источником измеренного положения TCP.

**Траектория** содержит практичные функции: таблицу точек, импорт/экспорт, графический редактор, проверку сегментов и проверку ограничений J1/J2/J3. Валидация прямых сегментов между точками лучше, чем проверка только самих waypoint-ов.

**Журнал событий** нужен оператору и наладчику. Ограничение журнала последними 300–500 записями допустимо для экрана, но архив должен сохраняться в файл или БД без удаления исторических данных.

### Что сейчас является демонстрацией или дублированием

| Экран или элемент | Фактическое состояние | Инженерное решение |
|---|---|---|
| `SCADA — мнемосхема` | Рисует статическую схему и показывает статус, который формируется внутри приложения | Оставить как overview, но маркировать источник каждого сигнала и качество данных |
| `SCADA — Серводвигатели` | Ток, момент, температура драйвера и following error частично синтезируются в `pril.py` | Разделить `LIVE`, `SIM`, `STALE`, `INVALID`; не показывать синтетические значения как телеметрию |
| `SCADA — Редукторы` | Наработка, смазка и вибрация заданы константами в `mech_rows` | Убрать из live-экрана до появления источника данных; оставить как модель обслуживания с отметкой `estimated` |
| `Энкодеры и питание` | Статусы энкодеров, STO, световой завесы и тормозов инициализируются как `OK`; часть значений генерируется формулами | Все safety-сигналы должны приходить из отдельного safety-интерфейса и иметь timestamp/quality |
| `Пневматика` | Давления и расход строятся синусами и случайным шумом | Перевести в отдельную группу технологических I/O с признаком `simulated` до подключения датчиков |
| `Энергопотребление` | Расчёт использует `U=47.8 V`, приближённые токи, `η=82%` и `Paux=36 W` | Переименовать в `Оценка энергопотребления`; для измерения нужны DC-link voltage/current и sampling timestamp |
| `PDL2: Эмуляция запуска` | Считает строки `MOVE` и печатает `OK`; синтаксический и семантический запуск PDL2 не выполняется | Называть `Dry-run parser`; перед отправкой нужен offline validator и режим read-only |
| `Утилиты winR1C-4` | Встроенная справочная база с заглушками для расширения | Оставить как справочник, не выдавать за интерфейс контроллера |
| `Открепить` | Удобно для наладчика, но не нужно на safety-critical операторском экране | Оставить только в инженерном режиме |

Отдельный дефект интерфейса: в `Robot.__init__` уже установлены аварии, I/O, температура, нагрузка и показатели, хотя соединения с контроллером нет. В `_render_logs` при пустом журнале автоматически создаются сообщения о «связи с R1C-4» и Modbus TCP. Это вводит оператора в заблуждение. Начальное состояние должно быть `DISCONNECTED`, а synthetic sample должен быть включён только явным переключателем.

### Чего не хватает для реальной сменной эксплуатации

Операторский экран должен показывать в верхней части одну строку состояния:

`Controller connection | sample age | mode | servo enable | STO | E-stop | safety gate | active alarm | data quality`.

Минимальные обязательные поля по каждой оси:

- commanded position и measured position;
- following error в единицах контроллера и в физических единицах;
- measured velocity и commanded velocity;
- motor current, rated/peak fraction;
- motor temperature и drive temperature с источником измерения;
- brake state для вертикальной оси;
- encoder validity, homing/calibration state;
- soft-limit margin и hardware-limit state;
- drive fault code и время последнего изменения;
- timestamp источника и возраст данных.

Для TCP нужны фактические `X/Y/Z` и ориентация, а рядом — расчётное значение из joint state и рассогласование `ΔTCP`. Сейчас `r.tcp` считается только по двум звеньям и задаёт `Z` равным J3. Это не полная Cartesian pose и не сравнение с реальным датчиком.

Для предиктивной диагностики нужны кольцевые тренды минимум по току, температуре, following error, скорости, вибрации и DC bus. Хранить только последний текстовый журнал недостаточно. Расчёт износа редуктора нельзя строить по «смазке 78%» из константы; нужны наработка, число циклов, спектр вибрации, температура, torque ripple и измеренный backlash.

## 2. ROS 2 и границы безопасности

Архив прямо называет пакет `read-only telemetry and digital-twin starter package`. Узел `r1c4_telemetry_node.py` читает JSON-файл, публикует `JointState`, `MotorDiagnostics` и `RobotTelemetry` раз в секунду и всегда ставит `read_only=True`. Это полезный адаптер для стенда, но это не подключение к R1C-4.

Есть четыре инженерных дефекта:

1. Параметры двигателей продублированы в Python-массивами `RATED`, `PEAK`, `KT`, `RATED_T`, `PEAK_T`, поэтому YAML не является единственным источником истины.
2. `motor_temperature_percent` из JSON может содержать `null`. Вызов `map(float, ...)` на `None` завершится ошибкой до публикации сообщения.
3. Публикация выполняется с фиксированным периодом 1 с без проверки возраста исходного snapshot. Поле `require_fresh_sample_ms` из `diagnostics.yaml` не используется.
4. Не публикуется отдельный `diagnostic_msgs/DiagnosticArray`, нет quality/status enum, нет времени измерения контроллера и нет статуса связи.

Минимальная архитектура ROS 2 должна быть такой:

```text
R1C-4 adapter, read-only
        |
        v
raw_controller_state  --->  state normalizer  ---> /joint_states
        |                         |              ---> /tf, /comau/cartesian_position
        |                         |              ---> /diagnostics
        v                         v
raw archive                  alarm manager ---> /comau/active_alarms
                                  |
                                  v
                            trend recorder
```

Для каждой группы данных нужен `source_timestamp`, `receive_timestamp`, `age_ms`, `quality` и `source_mode` (`LIVE`, `SIM`, `REPLAY`, `STALE`, `INVALID`).

## 3. Сопоставление параметров приводов с MuJoCo

### Данные из `motor_parameters.yaml`

| Ось | Rated current, A | Peak current, A | `K_t`, N·m/A | Rated torque, N·m | Peak torque, N·m | Thermal time constant, s |
|---|---:|---:|---:|---:|---:|---:|
| A1 | 5.703125 | 19.203125 | 0.227295 | 1.265625 | 4.453125 | 600 |
| A2 | 3.093750 | 10.000000 | 0.229980 | 0.640625 | 2.234375 | 570 |
| A3 | 1.406250 | 4.703125 | 0.246826 | 0.312500 | 1.109375 | 900 |
| A4 | 1.406250 | 4.703125 | 0.247559 | 0.312500 | 1.109375 | 900 |

### Что реально используется

`pril.py` создаёт собственный MJCF в `_build_mjcf()`. Файл `public/models/rebel_s6/rebel_s6.xml` приложением не загружается. Поэтому исправление только XML-файла не меняет поведение приложения.

В собственном MJCF заданы массы `3.0`, `1.8`, `1.2`, `0.5`, `0.1 kg` и диагональные инерции для нескольких тел. Эти величины не взяты из `motor_parameters.yaml`, а источник их происхождения в проекте не указан. Учитываются также общие `damping=0.15`, `frictionloss=0.02`, `armature=0.05`, а для J3 дополнительно `frictionloss=5.0`.

Приводы заданы так:

```xml
<motor name="M1" joint="J1" gear="1" ctrlrange="-356 356"/>
<motor name="M2" joint="J2" gear="1" ctrlrange="-112 112"/>
<motor name="M3" joint="J3" gear="1" ctrlrange="-536 536"/>
<motor name="M4" joint="J4" gear="1" ctrlrange="-16.6 16.6"/>
```

При `gear="1"` это обобщённая сила сочленения в единицах MuJoCo. Эти пределы не совпадают с YAML. Для A1 `356 N·m` против 1.265625 N·m rated motor torque. Для A2 `112 N·m` против 0.640625 N·m. Для A4 `16.6 N·m` против 0.3125 N·m. Для J3 смешаны линейная сила и данные двигателя, а коэффициент преобразования ball screw в архиве отсутствует.

В `set_target_positions()` используется одинаковый PD-регулятор `Kp=85`, `Kd=2.5` для всех осей. Он напрямую записывает вычисленную силу в `data.ctrl`. Постоянные времени двигателей не используются. Тепловая модель не используется. `K_t` не используется для формирования управляющего момента. Передаточные отношения и эффективность редукторов не используются. Ограничение скорости не задаётся actuator-ами.

Вместо паспортной телеметрии ток в `sim_tick()` вычисляется как:

```python
rated_curr = [5.7, 3.1, 1.4, 1.4][i]
torque_ratio = abs(self.physics.data.ctrl[i]) / self.physics.MOTOR_FORCES[i]
r.r1c4_axes[i]['curr'] = round(0.3 + torque_ratio * rated_curr, 2)
```

Температура создаётся синусом и случайным шумом. Это демонстрационные значения.

### Что нужно добавить в модель

Нужно сначала определить, в какой стороне передачи задаются параметры YAML. Для A1/A2 интерфейс показывает harmonic drive `1:100`, но в архиве нет паспортного подтверждения этого отношения. Пока оно не подтверждено, нельзя умножать моторный момент на 100 в safety-логике.

В конфигурацию добавить отдельную запись механики:

```yaml
motors:
  A1:
    rated_current_a: 5.703125
    peak_current_a: 19.203125
    torque_constant_nm_per_a: 0.227294921875
    rated_motor_torque_nm: 1.265625
    peak_motor_torque_nm: 4.453125
    thermal_time_constant_s: 600.0
    max_winding_temperature_c: 150.0
    gear_ratio: null             # заполнить по паспорту
    transmission_efficiency: null
    reflected_inertia_kg_m2: null
    coulomb_friction_nm: null
    viscous_friction_nms: null
    drive_time_constant_s: null
    max_joint_speed_si: null
```

Для MuJoCo правильная схема должна использовать motor-side control и явный transmission. Ниже приведён шаблон, в котором `GEAR_A1` и остальные значения обязаны прийти из проверенного паспорта:

```xml
<mujoco model="rebel_s6">
  <compiler angle="radian" autolimits="true"/>
  <option timestep="0.001" gravity="0 0 -9.81" integrator="implicitfast"/>

  <default>
    <joint damping="0" frictionloss="0" armature="0"/>
  </default>

  <actuator>
    <!-- ctrl is motor torque in N*m; gear maps it to joint generalized force -->
    <motor name="A1_motor" joint="J1"
           gear="GEAR_A1"
           ctrlrange="-4.453125 4.453125"/>
    <motor name="A2_motor" joint="J2"
           gear="GEAR_A2"
           ctrlrange="-2.234375 2.234375"/>
    <!-- For A3 this must be replaced by verified motor-torque-to-linear-force mapping. -->
    <motor name="A3_motor" joint="J3"
           gear="GEAR_A3_LINEAR"
           ctrlrange="-1.109375 1.109375"/>
    <motor name="A4_motor" joint="J4"
           gear="GEAR_A4"
           ctrlrange="-1.109375 1.109375"/>
  </actuator>
</mujoco>
```

Это шаблон, а не готовые числовые параметры: MuJoCo не принимает символы `GEAR_A1` в XML. До ввода чисел нужно измерить или получить из паспортов `gear_ratio`, КПД и conversion для J3.

Тепловое состояние следует интегрировать отдельно:

```python
def update_winding_temperature(temp_c, current_a, rated_a, dt, tau_s,
                                ambient_c=25.0):
    # I^2 heating normalized to rated current; calibration coefficient is explicit.
    heating = (abs(current_a) / rated_a) ** 2
    target = ambient_c + 100.0 * heating
    alpha = 1.0 - math.exp(-dt / tau_s)
    return temp_c + alpha * (target - temp_c)
```

Коэффициент `100.0` здесь также должен быть откалиброван по реальным температурным данным. Нельзя считать его паспортным параметром автоматически.

## 4. Проверка URDF/Xacro и причина смещения оси Z

### Несогласованности между моделями

В Xacro из архива:

- J1 origin `z=0`, а не `0.700`;
- J2 origin `x=0.475`, тогда как основной URDF и README используют `0.428`;
- J3 origin `x=0.275`, тогда как основной URDF использует `0.321`;
- J3 axis задан `0 0 1`, тогда как основной URDF и XML используют `0 0 -1`;
- J4 limit задан `±47.1239 rad`, что соответствует `±2700°`, но `velocity=10 rad/s` не соответствует указанным в комментариях `2400°/s`;
- в Xacro отсутствуют inertial и collision для большинства звеньев;
- визуальный mesh `link3-4.stl` подключён без согласования его абсолютных CAD-координат с link frame.

В основном URDF из репозитория кинематические типы правильные: J1/J2/J4 `revolute`, J3 `prismatic`. Но визуальные STL содержат абсолютные CAD-координаты, а `origin` визуальных элементов оставлен нулевым. При этом joint origins одновременно перемещают кинематические frames. Это создаёт риск двойного смещения.

### Измеренные границы STL и заводской диапазон Axis 3

В `manual/_lb-rc-rebel_s-stm_en.pdf`, §2.5.2, Table 2.2 «Robot Rebel-S6 technical features», для Axis 3 прямо указан ход `-50 mm / +150 mm` со скоростью `1300 mm/s`. В принятой системе координат проекта это означает: `-50 mm` — вниз, `+150 mm` — вверх.

Для трёх файлов оси Z получены одинаковые вершины:

```text
X = 730.5144043 ... 769.5 mm
Y = -19.5       ... 19.5 mm
Z = 120.0       ... 530.0 mm
```

Геометрический центр bounding box равен примерно `(750.0072, 0, 325.0) mm`. Вершины файлов `link3-4 min.stl`, `link3-4.stl` и `link3-4max.stl` совпадают побайтно на уровне геометрических данных. Различаются только SHA-256 файлов, поэтому по этим файлам невозможно вычислить реальные крайние положения −50 и +150 мм.

Это объясняет, почему текущий код использует ручную формулу:

```python
j3_m = ((j3_mm + 50.0) * 0.74 - 133.0) / 1000.0
```

Числа `0.74` и `133.0` не выводятся из предоставленных STL. Кроме того, комментарий говорит, что применяется `-j3_m`, а код фактически применяет `+j3_m`:

```python
T_r3 = self._T_translation([0, 0, j3_m])
```

При этой формуле J3=`-50` даёт `-133 mm`, а J3=`+150` даёт `+15 mm`. Ход равен `148 mm`, а не паспортным `200 mm`. Это прямой источник неверного положения третьего звена.

### Исправленный кinematic fragment

Ниже приведён вариант, согласованный с абсолютными CAD-координатами номинального STL и с заводским направлением Axis 3: `-50 mm` — нижнее положение, `+150 mm` — верхнее положение. Он не подменяет измерительную калибровку CAD-нулевой позы.

```xml
<!-- frames are at the nominal CAD reference position -->
<joint name="joint_a1" type="revolute">
  <parent link="base_link"/>
  <child link="link1"/>
  <origin xyz="0 0 0.700" rpy="0 0 0"/>
  <axis xyz="0 0 1"/>
  <limit lower="-2.303835" upper="2.303835"
         effort="1.265625" velocity="7.853982"/>
</joint>

<joint name="joint_a2" type="revolute">
  <parent link="link1"/>
  <child link="link2"/>
  <origin xyz="0.428 0 0" rpy="0 0 0"/>
  <axis xyz="0 0 1"/>
  <limit lower="-2.617994" upper="2.617994"
         effort="0.640625" velocity="12.566371"/>
</joint>

<joint name="joint_a3" type="prismatic">
  <parent link="link2"/>
  <child link="axis3"/>
  <!-- z=0.520 m is the nominal upper carriage reference used by the STL layout -->
  <origin xyz="0.321 0 -0.180" rpy="0 0 0"/>
  <!-- COMAU manual: -50 mm is down, +150 mm is up. -->
  <axis xyz="0 0 1"/>
  <limit lower="-0.050" upper="0.150"
         effort="160.0" velocity="1.300"/>
  <dynamics damping="2.0" friction="0.5"/>
</joint>

<joint name="joint_a4" type="revolute">
  <parent link="axis3"/>
  <child link="link4"/>
  <origin xyz="0 0 -0.189" rpy="0 0 0"/>
  <axis xyz="0 0 1"/>
  <limit lower="-47.123890" upper="47.123890"
         effort="0.3125" velocity="41.887902"/>
  <dynamics damping="0.1" friction="0.05"/>
</joint>
```

Если mesh остаётся в абсолютной CAD-системе координат, для `link4` должен быть задан visual origin, который переводит mesh в frame J4. Для nominal frame около `(0.749, 0, 0.331) m`:

```xml
<link name="link4">
  <visual>
    <origin xyz="-0.749 0 -0.331" rpy="0 0 0"/>
    <geometry>
      <mesh filename="$(arg mesh_dir)/link3-4.stl"
            scale="0.001 0.001 0.001"/>
    </geometry>
    <material name="robot_dark"/>
  </visual>
</link>
```

Это согласует номинальную CAD-геометрию с frame, но не доказывает, где физически находятся −50 и +150. Для этого нужны два STL с реально разными координатами или измеренные координаты carriage при обоих значениях J3.

### Рекомендуемая замена ручной формулы в `Robot3DView`

Удалить эмпирическую формулу и использовать одну калибровочную модель:

```python
# q3_mm is the controller value: -50 ... +150 mm.
# z_ref_m is the measured CAD/reference height at q3_ref_mm.
q3_ref_mm = 0.0
z_ref_m = 0.520
axis_sign = 1.0   # -50 mm is down; increasing J3 moves the spindle upward
j3_m = axis_sign * (j3_mm - q3_ref_mm) / 1000.0
T_r3 = self._T_translation([0.0, 0.0, j3_m])
```

Если измерения покажут, что шкала контроллера не совпадает с геометрическим ходом, использовать affine calibration, но хранить её в YAML и показывать оператору:

```yaml
j3_calibration:
  controller_min_mm: -50.0
  controller_max_mm: 150.0
  measured_min_z_m: null
  measured_max_z_m: null
  sign: 1
```

До заполнения `measured_min_z_m` и `measured_max_z_m` нельзя утверждать, что 3D-модель соответствует реальному роботу.

## 5. Исправления в логике программы по приоритету

### P0: до подключения реального робота

1. Запретить команды движения из приложения. Архивный ROS 2-пакет уже read-only; это свойство нужно сохранить.
2. Заменить стартовый статус `ONLINE` и «связь установлена» на `DISCONNECTED`.
3. Добавить явный переключатель `SIMULATION / REPLAY / LIVE READ-ONLY`.
4. Передавать во все виджеты структуру `Signal(value, source, timestamp, quality)`.
5. Удалить или маркировать синтетические температуры, вибрацию, энкодеры, тормоза, STO, пневматику и following error.
6. Сделать один источник кинематических констант и генерировать из него URDF/MJCF/3D transforms.
7. Заблокировать E-STOP/RESET как элементы safety UI, если они не связаны с реальной safety-цепью. В текущем коде они меняют только Python-состояние.

### P1: корректность модели

1. Переписать `_build_mjcf()` так, чтобы он загружал единственный проверенный MJCF, а не создавал вторую модель с другими параметрами.
2. Удалить `MOTOR_FORCES` и заменить его на конфигурацию по осям с единицами и стороной передачи.
3. Добавить реальные `gear`, torque/force limits, velocity limits, armature, viscous friction, Coulomb friction, brake behavior и actuator time constant.
4. Добавить тепловую модель на основе `thermal_time_constant_s`.
5. Для J3 отдельно описать преобразование момента двигателя в линейную силу. В архиве для этого нет lead, efficiency и transmission data.
6. Добавить tests на forward kinematics, inverse kinematics, крайние положения, знак J3 и соответствие TCP STL.

### P2: диагностика и предиктивный анализ

1. Создать recorder с CSV/SQLite/Parquet и неизменяемым raw layer.
2. Хранить тренды с частотой, достаточной для анализа привода и вибрации. Один snapshot в секунду подходит для обзорного экрана, но не для torque ripple или backlash.
3. Рассчитывать rolling RMS, peak, crest factor, temperature slope, current-at-velocity, following-error RMS и TCP residual.
4. Ввести состояния `NORMAL`, `WARNING`, `CRITICAL`, `STALE`, `INVALID` с hysteresis и debounce.
5. Для редукторов добавить отдельную модель наработки и backlash measurement. Статическая строка `94%` смазки не является диагностикой.
6. Не разрешать кнопку «Очистить» удалять аудит-историю. Она должна очищать только представление или закрывать alarm, сохраняя событие.
7. Экспортировать ошибки вместе с timestamp, controller code, axis, severity, raw payload и состоянием safety chain.

## 6. Критерии приёмки после исправлений

Проект можно считать подготовленным к следующему этапу, когда выполнены все условия:

- один URDF/Xacro и один MJCF дают одинаковые типы сочленений, оси, нулевую позу и лимиты;
- при J3=`-50` и J3=`150` измеренный TCP совпадает с двумя calibration fixtures;
- 3D mesh не меняет масштаб и не получает двойной translation;
- все live-поля имеют timestamp и quality;
- synthetic mode визуально отличается от live read-only;
- `MotorDiagnostics` публикуется без падения на `null` и stale snapshot;
- ток, момент и температура имеют единицы и явно указанную сторону передачи;
- E-STOP на экране не называется действующим safety E-STOP без физической подтверждённой цепи;
- тесты покрывают единицы `deg/rad`, `mm/m`, знак J3, limit boundaries и TCP residual;
- журнал сохраняет исходные события и не создаёт фиктивное сообщение о соединении.

## References

[1]: https://github.com/Vixus135/Diplom "Vixus135/Diplom repository"
[2]: https://github.com/Vixus135/Diplom/blob/master/pril.py "Robot Digital Twin Manager source file"


## 7. Реализованный безопасный baseline после аудита

В `pril.py` добавлен явный источник runtime: `SIMULATION` и `REAL ROBOT (READ-ONLY)`. В режиме симуляции команды пульта остаются направленными на MuJoCo. В read-only режиме запускается отдельный daemon-поток `Ros2ReadOnlyWorker`, который при наличии `rclpy` в Windows/Pixi подписывается на `/joint_states`; UI-поток получает потокобезопасный snapshot и переводит ROS-единицы (rad/m) в единицы пульта (deg/mm). Если `rclpy` отсутствует, worker завершается с ошибкой без блокировки PyQt5 и без попытки отправить команду.

`CommandArbiter` запрещает смешивание источников управления. В текущей поставке `REAL_COMMAND` не включён, Servo On намеренно остаётся fail-closed, а физический R1C-4 transport не добавлен. Это соответствует имеющимся материалам: в них есть read-only telemetry boundary, но нет верифицированного протокола команд, safety PLC/STO interlock и процедуры разрешения движения. Важно: кнопки E-STOP/RESET в симуляции меняют состояние приложения и симуляционного арбитра, но не являются физической цепью безопасности.

Generated MJCF в `_build_mjcf()` теперь явно использует `timestep=0.002`, `integrator=implicitfast`, Newton solver, elliptic cone и `impratio=10`. Visual meshes остаются без collision contacts (`contype=0`, `conaffinity=0`), поэтому contact tuning не выдаётся за проверенную физику столкновений. Python PD удалён из `set_target_positions()`: targets передаются в MuJoCo `position` actuators, где gains, critical damping (`dampratio=1`) и bounded `forcerange` определены один раз. Это устраняет прежнее двойное управление.

Пределы A1, A2 и A4 в baseline заменены на пиковые motor-side torque из файла приводов: 4.453125, 2.234375 и 1.109375 N·m соответственно. Это не joint-side limits: gear ratio, КПД и reflected inertia в предоставленных материалах отсутствуют. Для J3 используется только временный simulation envelope 160 N; это не паспортная сила, так как lead шарико-винтовой передачи, pulley ratio и КПД не предоставлены. Значения `kp` также являются численными baseline для устойчивого стенда, а не измеренными параметрами drive tuning.

Публичный reference `public/models/rebel_s6/rebel_s6.xml` синхронизирован по J3: axis `0 0 1`, range `-0.05 0.15`; приложение по-прежнему строит generated MJCF, поэтому reference XML не следует считать фактическим runtime source. Тесты дополнены проверками J3=`-50`, `0`, `30`, `150` mm, положительного направления в URDF и reference MJCF, а также отсутствия старых эмпирических actuator limits.

В sandbox выполнены `python3 tests/test_j3_geometry_calibration.py`, `py_compile` для `pril.py`, `control_runtime.py` и ROS helper, XML parse для URDF/MJCF/Xacro и `git diff --check`. Runtime MuJoCo, PyQt5 и Windows/Pixi ROS 2 не запускались в этой среде, поэтому solver/actuator XML должен быть дополнительно проверен в Windows Pixi environment с установленным MuJoCo и `rclpy`.

### Уточнение после перехода на position actuators

После перехода с `motor` на `position` actuator поле `data.ctrl` содержит целевую позицию, а не момент. Поэтому диагностический baseline использует `data.actuator_force`, ограниченный соответствующим provisional peak envelope; это всё ещё оценка симуляции, а не измеренный ток. Перевод усилия в ток требует подтверждённых `K_t`, стороны передачи и коэффициентов привода, а для live-режима — фактического сообщения диагностики.

## 8. Коррекция по наблюдаемому поведению симуляции

По результату визуальной проверки причиной выраженного движения «как качели» не является моделируемое проскальзывание редуктора: в текущем MJCF нет ни упругости редуктора, ни backlash-модели. Основная причина — position actuators были ограничены motor-side моментами при неизвестных передаточных отношениях, из-за чего виртуальные приводы насыщались и не удерживали задаваемую позу. Это давало отставание цели, резкое восстановление и визуально маятниковую динамику.

В baseline изменены контуры J1/J2/J3/J4: повышены `kp`, оставлен критический `dampratio=1`, добавлены явные индивидуальные damping/armature/frictionloss, а simulation hold envelopes установлены `80`, `60`, `160`, `20` в нативных обобщённых единицах. Эти числа не являются паспортными joint torque/force limits; они нужны только для устойчивой демонстрационной модели до получения gearbox ratios, screw lead, efficiency и reflected inertia. Если требуется паспортная динамика, эти значения должны быть заменены расчётными limits после получения transmission data.

По запросу пользователя номинальная CAD/reference высота J3/J4 снижена на `120 mm`: generated MJCF и 3D transform используют `J3_NOMINAL_Z_SHIFT_M=-0.120`, URDF J3 origin изменён с `z=-0.180` на `z=-0.300`, а metadata reference pivot J3/J4 синхронизированы. Диапазон контроллера не изменён: `J3=-50 mm` остаётся нижним положением, `J3=+150 mm` — верхним.

MuJoCo runtime недоступен в текущем sandbox (`ModuleNotFoundError: mujoco`), поэтому оценка коэффициентов и отсутствие раскачки должны быть подтверждены запуском приложения в Pixi/Windows. Следующий обязательный тест — step-response для каждой оси с записью `qpos`, `qvel`, `actuator_force`, `qfrc_constraint` и фактическим временем установления; без этого нельзя объявлять baseline окончательно откалиброванным.

## 9. Проверка смещения второго плеча и дополнительное ужесточение

Повторная проверка bbox показала, что `link1/link2` interface находится около `x=0.461 m`, а bbox `link4` имеет `x_min=0.7305144043 m` и `x_max=0.7695 m`, то есть измеряемый геометрический центр `x=0.7500072 m`. В разных частях проекта ранее одновременно использовались `0.428/0.461` для J2 и `0.744/0.807` для J3/J4. Это создавало рассогласование между URDF, reference MJCF, generated MJCF и runtime visual pivot. Теперь цепь унифицирована: J2=`0.461 m`, J3/J4=`0.7500072 m`, а относительный URDF origin J3=`0.2890072 m`.

Для более жёсткой simulation response timestep уменьшен до `0.001 s`, на один UI tick выполняется 10 MuJoCo substeps, `dampratio` увеличен до `2` (overdamped baseline), а position gains повышены до J1/J2/J3/J4 = `1800/1400/3000/300`. Simulation hold envelopes увеличены до `120/100/250/40` в native generalized units. Это должно убрать заметное отставание цели и ring-down, но не является доказательством паспортной динамики; передаточные отношения редукторов всё ещё отсутствуют.

## 10. Исправление фактического положения link4 и J2 calibration

Предыдущего изменения `p3/p4` было недостаточно для визуального смещения `link4`: в `Robot3DView.update_joints()` при нулевой позе относительная delta-трансформация равна identity, поэтому исходный абсолютный STL оставался на прежней высоте. Исправление теперь выполнено явно: `gp_link4` и `gp_tool` получают `J3_NOMINAL_Z_SHIFT_M`, а для `deltas['link4']` добавлена отдельная `nominal_link4` translation. Поэтому link4 действительно опускается на `-120 mm` уже в нулевой позе.

Для J2 введена отдельная активная calibration correction `+10 mm`: исходная ось `x=0.461 m` заменена на `x=0.471 m`. Эта поправка является гипотезой пользователя, а не подтверждённой заводской координатой, поэтому она вынесена в `J2_PIVOT_X_M` и отмечена комментариями в коде, URDF, reference MJCF, manifest и README. J3/J4 остаются на абсолютном bbox-derived `x=0.7500072 m`, а относительный J3 origin после поправки J2 равен `0.2790072 m`.

Тесты отдельно проверяют, что link4 переносится не только изменением pivot, но и явной nominal mesh translation.

## 11. Исправление визуального движения и переходных процессов

Причина визуально неподвижного вертикального звена была двойной. Во-первых, `link3.stl` в поставленных материалах пустой, поэтому отдельная геометрия link3 не отображается; видимая «палка» — это `link4.stl`. Во-вторых, 3D update был оптимизирован так, что выполнялся только при открытой вкладке Overview. При редактировании значения на пульте модель оставалась визуально stale до возврата на Overview. Теперь `view_3d.update_joints(r.joints)` вызывается на каждом simulation tick, а link4 имеет явную nominal translation и получает J3 displacement.

По последней настройке пользователя программный command slew limiter удалён: редактирование J2 `+150° -> -150°` снова передаёт новую цель напрямую. Плавность теперь формируется только физикой MuJoCo через position actuator, `dampratio=2`, damping и substeps; это исключает дополнительную программную задержку.

Причина начального падения J3 примерно на несколько миллиметров была в том, что после `reset()` qpos устанавливался в текущую позу, но `data.ctrl` position actuator оставался равным нулю до следующего UI tick. Для вертикального слайда это означало краткий переход к нулевой цели под действием gravity. Теперь `reset()` одновременно записывает `data.ctrl[i]=pos` и обнуляет qvel, поэтому actuator удерживает J3 уже на первом физическом substep.

## 12. ROS 2: дистанционное управление и результат проверки

### 12.1. Что следует из лекции 14–16 и официальной документации

В приложенной лекции рассмотрены nodes, topics, services, actions, parameters, DDS, micro-ROS и MoveIt 2. Для данного манипулятора наиболее важны actions/topics ROS 2, MoveIt 2 и `ros2_control`. Лекция не определяет специальную «версию ROS 2 для удалённого управления». Официальный дизайн ROS 2 on DDS описывает распределённое discovery: узлы на разных компьютерах могут обмениваться через DDS/RTPS без центрального ROS 1 master. Это обеспечивает транспорт и обнаружение, но не предоставляет протокол управления COMAU и не заменяет safety chain.

MoveIt 2 является слоем кинематического планирования и исполнения манипулятора. В типовой конфигурации он отправляет `FollowJointTrajectory` action в `JointTrajectoryController`. `ros2_control` предоставляет controller manager, контроллеры и hardware interface. Последний компонент является фактической границей с устройством; без production `SystemInterface` для R1C-4 цепочка не может управлять физическим роботом. `micro-ROS` предназначен прежде всего для microcontroller/embedded endpoints и не является готовым R1C-4 remote driver.

Таким образом, корректная формула для дистанционного управления такова: ROS 2 + DDS/RMW network transport + MoveIt 2 или teleoperation/command node + `ros2_control` + проверенный R1C-4 adapter + независимые E-stop/STO и межблокировки. Ни один из первых трёх компонентов сам по себе не даёт права или возможности безопасно двигать реальный манипулятор.

### 12.2. Что проверено в текущем репозитории

Статический checker `tools/check_ros2_control_files.py` успешно прошёл: Xacro разбирается как XML, четыре joint name согласованы с YAML, а mock boundary и position controller присутствуют. Конфигурация использует `mock_components/GenericSystem`, поэтому `rebel_s6_controllers.yaml` сейчас годится для integration-теста, а не для R1C-4.

В текущей Linux sandbox-среде отсутствуют исполняемые `pixi` и `ros2`, поэтому фактический Windows/RoboStack Humble bring-up, запуск `rclpy`, DDS discovery и `ros2 topic echo` здесь не выполнялись. В `pixi.toml` заявлены RoboStack Humble packages, однако lock regeneration и native Windows install должны быть проверены на Windows. Также обнаружено, что в репозитории нет файла `ros2/launch/rebel_s6_stack.launch.py`, хотя задача `start-stack` на него ссылается. Команда `r1c4-bridge` присутствует только в комментарии; production bridge не реализован.

### 12.3. Разрешённый план проверки

Первый этап выполняется локально на mock hardware: `pixi install`, `pixi run ros2-control-check`, запуск только `joint_state_broadcaster`, затем проверка `/joint_states`, TF, единиц, limits и timestamps. После этого можно подключить RViz/MoveIt 2 к mock-модели и проверить `FollowJointTrajectory` без физического робота. Для межмашинного теста на Windows необходимо одинаково задать `ROS_DOMAIN_ID`, выбрать совместимый `RMW_IMPLEMENTATION`, разрешить DDS-трафик в firewall и проверить discovery; конкретный RMW не является отдельным режимом управления роботом.

`ForwardCommandController` не следует включать на физическом hardware до верификации arbitration, mode selection, watchdog, Servo On, E-stop, STO, fault reset и реакции на потерю связи. В текущем проекте сохранены только simulation, mock и ROS 2 read-only режимы. Полная схема и безопасная последовательность записаны в `ros2_control/REMOTE_CONTROL_ARCHITECTURE.md`.

## References for section 12

[3]: https://design.ros2.org/articles/ros_on_dds.html "ROS 2 on DDS"
[4]: https://control.ros.org/ "ros2_control documentation"
[5]: https://moveit.picknik.ai/humble/doc/examples/controller_configuration/controller_configuration_tutorial.html "MoveIt 2 low-level controller configuration"
[6]: /home/ubuntu/upload/Лекция14-16.pdf "User-provided Lectures 14–16"


## 13. Подтверждённые сведения из `manuals/manual` и границы удалённого управления

Ветка проекта с руководствами была проверена отдельно: [Vixus135/Diplom/manuals/manual](https://github.com/Vixus135/Diplom/tree/manuals/manual). PDF являются Git LFS-объектами; для анализа использовались скачанные media-объекты и текстовая транскрипция. Сводка с именами документов и локальными материалами сохранена в `comau_audit/comau_manuals_2026-12-13_notes.md`.

### 13.1 Что подтверждено документами

| Предмет | Статус | Подтверждение |
|---|---|---|
| Диапазон Axis 3 Rebel-S6 | `documented` | `_lb-rc-rebel_s-stm_en.pdf`: `-50 mm / +150 mm`, направление принято в проекте как `-50` вниз и `+150` вверх |
| Ethernet RJ45 R1C-4 | `documented` | `_lb-rc-r1c_4-stm_en.pdf`: Ethernet/PC connection и сетевые варианты контроллера |
| Profinet / EtherNet/IP | `documented, option/configuration dependent` | `_lb-rc-r1c_4-stm_en.pdf`: соответствующие fieldbus options |
| Remote automatic mode | `documented` | `_lb-rc-r1c_4-stm_en.pdf`, разделы 4.5–4.6 |
| Remote DRIVE ON / START / HOLD / DRIVE OFF | `documented` | Сигналы `$GI[17]..$GI[20]`, состояния `$GO[17]..$GO[20]` и процедуры remote mode |
| Heartbeat | `documented` | `$GO[32]` меняет состояние с периодом около 330 ms и предназначен для контроля связи от PLC |
| PDL2 TCP/UDP sockets | `documented, option-dependent` | `lb-0-0-pdl-tp5.pdf`, §9.4: нужен software option `PDL2 Read/Write on TCP/IP`, Part Code `CR17926300` |
| TCP file channel | `documented` | `NETT:`, `DV_CNTRL` code 30 connect и 31 disconnect; manual содержит client/server examples |
| UDP file channel | `documented` | `NETU:` и UDP socket section в PDL2 manual |
| PDL2 telemetry candidates | `documented names, semantics/configuration require validation` | `$CRNT_DATA`, `$MTR_CURR`, `$NET_*`, `$REMOTE`, `$REM_*`, I/O/alarm/status groups |
| Arbitrary ROS 2 joint streaming | `not verified` | В найденных документах нет готового ROS 2 driver и нет доказательства, что Ethernet RJ45 принимает произвольные joint commands |
| Physical E-stop/STO bypass through application | `not permitted` | Remote procedures explicitly depend on controller checks, selector state, alarms and safety chain |

### 13.2 Инженерный вывод

`REMOTE` в документации COMAU — это режим работы контроллера и часть штатной safety/PLC-интеграции. Это не название ROS 2-дистрибутива и не разрешение приложению напрямую управлять сервоприводами. Штатная последовательность проверяет положение селектора REMOTE, отсутствие аварии, DRIVE OFF/DRIVE ON, наличие holdable program и другие условия. Поэтому будущий ROS 2 boundary должен быть разделён на:

1. read-only telemetry adapter;
2. отдельный safety/permission boundary на стороне контроллера и PLC;
3. только после верификации — ограниченный command adapter с watchdog, heartbeat, sequence numbers, timeout и fail-closed поведением.

До подтверждения установленных опций R1C-4, лицензии `CR17926300`, адресации, PDL2-программы, формата кадров, единиц, watchdog и процедуры FAT/SAT физические команды в этот проект не добавляются. `ForwardCommandController` в текущем репозитории остаётся только mock integration и не является драйвером R1C-4.

### 13.3 Следующий безопасный этап

Первым программным этапом следует реализовать dependency-free read-only адаптер и mock TCP harness под Windows/Pixi. Адаптер должен принимать только явно определённый тестовый payload, валидировать длину/версию/CRC или framing, переводить документированные поля в snapshot с `source`, `timestamp`, `quality` и маркировать отсутствующие поля как `UNKNOWN`. Он не должен посылать `$GI` команды, `DRIVE ON`, `START`, `HOLD` или `DRIVE OFF` на реальный контроллер.

Применение C5E motion interference regions в GUI Safety Zones также нельзя считать эквивалентом safety zones контроллера: это отдельная модель ограничений/интерференции, которую нужно сопоставить по документированным координатным системам и затем явно подписать как simulation/planning zone либо controller safety zone.
