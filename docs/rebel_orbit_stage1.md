# Этап 1 — аудит и автономный ROS 2 read-only тест

База приложения: master @ 7f3167336728cae9b6169e05b16b6b4bba250098.
Ветка разработки: rebel-orbit. Master и другие ветки не изменяются.

## Архитектура
GUI pril.py ↔ ROS 2 ↔ адаптер на ноутбуке ↔ Ethernet ↔ Automation Runtime
на X20CP1382 (IF2/обычный Ethernet) ↔ IF3 POWERLINK MN 240 ↔ X20IF1083-1
(CN, ожидаемый адрес 146) ↔ COMAU R1C-4. Automation Studio — IDE, а не
обязательный участник рабочего обмена. COMAU управляет своими приводами.
X20IF1083-1 не является MN в этой внешней сети.

## Что реально есть в исходниках
- control_runtime.py уже реализует Ros2ReadOnlyWorker; резервные pril-файлы
  используют его же. Актуальный pril.py уже содержит режимы ReadOnly и
  LiveSync с порогами свежести 0,5 и 2 с. Перенос старого GUI целиком не нужен.
- [IoMap.iom](https://github.com/Vixus135/for-helping/blob/automation-studio/BackupForSure/rebelS1/Physical/Config_rebelS/X20CP1382_RT/IoMap.iom)
  привязывает четыре DINT к входным объектам POWERLINK.
- [Communication/Main.c](https://github.com/Vixus135/for-helping/blob/automation-studio/BackupForSure/rebelS1/Logical/Communication/Main.c)
  использует UDP/12051 для текстовых данных датчиков. Положения суставов там пока не кодируются.
- [laboratory_soft.pdl](https://github.com/Vixus135/for-helping/blob/automation-studio/BackupForSure/laboratory_soft.pdl)
  выбирает режим по FMI[2], ID палеты по FMI[3]. Это программа COMAU,
  не C-программа Automation Studio; в этом файле нет публикации положений суставов в FMO.
  Другие загруженные программы COMAU не проверены.

| ROS JointState name | B&R global DINT | POWERLINK input object | ROS unit |
|---|---|---|---|
| J1 / joint_a1 | comau_j1_raw | 0x201B | rad |
| J2 / joint_a2 | comau_j2_raw | 0x201C | rad |
| J3 / joint_a3 | comau_j3_raw | 0x201D | m |
| J4 / joint_a4 | comau_j4_raw | 0x201E | rad |

Суффикс Real в имени канала не означает IEC REAL: I/O Mapping использует DINT.
Масштаб/знак/нулевые точки реальных сырых данных необходимо подтвердить по PDL,
фактической карте COMAU и независимым показаниям TP5. Нельзя автоматически
применять деление на 1000 только на основании констант командного FB.
Скорости, усилия и статус ACOPOS пока не имеют подтверждённых источников:
не выдавать нули за измерения. В JointState допустимы пустые velocity/effort.

## Проверка без робота (Windows, два окна PowerShell)
В обоих окнах перейти в папку проекта после pixi install.
Использовать отдельный ROS_DOMAIN_ID для теста, например 42. Не запускать
параллельно с физическими драйверами, даже если исходный PLC недоступен.

Окно 1:
```powershell
$env:ROS_DOMAIN_ID = "42"
pixi run ros2-mock-telemetry
```
Окно 2:
```powershell
$env:ROS_DOMAIN_ID = "42"
$env:COMAU_MOCK_TELEMETRY = "1"
pixi run app
```
Выбрать ReadOnly. GUI маркирует источник MOCK и слушает
/comau/mock_joint_states, а не /joint_states. Проверить движение только
цифровой модели и блокировку физических команд. Остановить mock через Ctrl+C:
через 0,5 с — устаревшие данные; через 2 с — потеря связи. Для обычного
read-only при следующем запуске убрать переменную:
```powershell
Remove-Item Env:COMAU_MOCK_TELEMETRY -ErrorAction SilentlyContinue
```

Unit-тест (без ROS, PyQt и робота): `pixi run ros2-state-test`.
Тест проверяет имена/единицы/порядок, дубликаты, длины, NaN/Inf, отсутствие
неизмеренных параметров и изоляцию mock-топика. Отдельно нужны реальные
Windows/Pixi/GUI испытания и тест аппаратной связи.

## Дальше
1. Согласовать транспорт. Рекомендация: отдельная версия протокола UDP
   read-only (существующая AsUDP реализация уже есть), не ломать UDP/12051
   старых датчиков. OPC UA — альтернатива при подтверждённой поддержке AR D04.52.
2. Согласовать и документировать пакет телеметрии: версия, sequence, валидность
   ModuleOk/LinkOk, четыре сырых DINT, отдельные признаки доступных данных.
   Пока ModuleOk FALSE, не публиковать реальные положения как валидные.
3. Реализовать mock/парсер и только затем PLC sender и ROS узел /joint_states.
4. После восстановления POWERLINK сравнить статические положения с TP5.
5. Services, Action и JOG проектировать отдельно. Service response не
   гарантирует физического выполнения; нужна фактическая обратная связь.
   Не включать Drive On, сброс E-stop, движение, произвольную запись I/O.
   Отмена Action — не E-stop; watchdog — не сертифицированная safety-функция.
