# Файлы Automation Studio для COMAU

В корне репозитория находится **AutomationStudio_Telemetry.zip** —
отдельный архив программных файлов для B&R Automation Studio 4.5.
Распакуйте его и прочитайте README.md. Это не Python-приложение.

- [Исходники Telemetry](plc_bridge/automation_studio/Telemetry)
- [Подробная инструкция](docs/rebel_orbit_stage3.md)
- [Подготовка отдельной копии AS](plc_bridge/automation_studio/README.md)
- [Оригинальный полный проект rebelS1](https://github.com/Vixus135/for-helping/tree/automation-studio/BackupForSure/rebelS1)

Программа prepare_as_project.py (в ZIP) из вашего локального оригинального
rebelS1 создаёт отдельную папку с rebelS1.apj и добавленной Telemetry.
Полноценная подготовленная офлайн-копия из оригинального проекта
предоставлена отдельно; полный AS-проект не дублируется в этой ветке
приложения. Ничего не загружайте на действующий контроллер без проверки
преподавателем. Задача Telemetry не назначена на циклический класс, I/O
Mapping не изменён и отправка по умолчанию выключена.
