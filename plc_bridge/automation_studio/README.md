# Automation Studio 4.5 — Telemetry (только диагностическая отправка)

В этом комплекте находится отдельная ANSI C программа Telemetry из этапа 3.
Она предназначена для проекта rebelS1 контроллера B&R X20CP1382, а не для
самостоятельного запуска на Windows.

- Telemetry/ANSIC.prg, Main.c, Variables.var, br_telemetry_frame.h/.c
- Global.var.additions.txt — две диагностические переменные для I/O Mapping
- prepare_as_project.py — необязательный офлайн-помощник подготовки новой
  копии оригинального проекта, который переносит программу в Logical View.
- INTEGRATION.md — детальная инструкция этапа 3, также доступна в
  [GitHub](https://github.com/Vixus135/Diplom/blob/rebel-orbit/docs/rebel_orbit_stage3.md).

## Если есть оригинальный проект rebelS1

Распаковать этот ZIP и открыть PowerShell в распакованной папке.
Указать исходную папку, где находится rebelS1.apj, и новое, несуществующее
имя папки (не внутри исходной):

```powershell
python prepare_as_project.py "C:\Projects\BackupForSure\rebelS1" "C:\Projects\rebelS1_telemetry_review"
```

Помощник создаёт новую копию .apj, Logical и Physical, добавляет в
Logical/Package.pkg объект Telemetry и две переменные в Global.var.
Исходный проект не меняется. Старые Binaries, Temp, пользовательские
настройки и lock-файл не копируются. Все исходные Physical и библиотеки
Logical сохраняются. Если найдено отличие ожидаемого проекта, существующая
Telemetry, диагностические переменные или занятая папка — скрипт
останавливается, не перезаписывает их.

Открыть новый rebelS1.apj в Automation Studio 4.5. В Logical View уже есть
Telemetry. Она не назначена на циклическую задачу и не отправляет трафик.
Нужно с преподавателем проверить I/O Mapping LinkOk / ModuleOk, выбрать
допустимую свободную task class, локально собрать проект. Не выполнять
Transfer на действующую установку. Все изменения физических конфигураций,
параметров и запуска согласовать с ответственным специалистом.

У существующей программы Communication, Powerlink XDD, config Cpu.sw и
IoMap.iom изменений нет. Telemetry не управляет приводами и не получает
команды; SampleValid остаётся FALSE, по умолчанию tel_enable=FALSE, IP
пустые. Физической калибровки и проверки AsUDP на PLC ещё нет.

Исходный проект: https://github.com/Vixus135/for-helping/tree/automation-studio/BackupForSure/rebelS1
