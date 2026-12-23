# Подготовка к интеграции в B&R Automation Studio 4.5

**Этап 3:** [готовый исходный код диагностической программы Telemetry и пошаговая инструкция](../docs/rebel_orbit_stage3.md). Ниже — исходное описание кодека этапа 2. Сборка в Automation Studio и проверка на реальной установке ещё не выполнены.

Это **эталонный кодек телеметрии**, не готовый загружаемый PLC-проект.
Он проверен компилятором C99 и сравнением с Python на ПК, не компилятором B&R.
Исходный проект for-helping: BackupForSure/rebelS1. Не заменять текущую
Communication/Main.c, не менять hardware/XDD, не загружать на лабораторную
установку без проверки и разрешения.

## Точные источники

Проверено по IoMap.iom и Global.var ветки automation-studio:

| Данные | Переменная B&R | Подтверждено |
|---|---|---|
| J1 raw | comau_j1_raw : DINT | OutJoint1Real_I201BIn, %ID |
| J2 raw | comau_j2_raw : DINT | OutJoint2Real_I201CIn, %ID |
| J3 raw | comau_j3_raw : DINT | OutJoint3Real_I201DIn, %ID |
| J4 raw | comau_j4_raw : DINT | OutJoint4Real_I201EIn, %ID |
| IF3 link | предложено comau_link_ok : BOOL | вручную связать с IF3 / LinkOk |
| Node 146 health | предложено comau_module_ok : BOOL | вручную связать с X20IF1083-1_COMAU_64 / ModuleOk |
| source sample quality | предложено comau_sample_valid : BOOL | реального источника пока нет: FALSE |

Последние три **не существовали в Global.var** и не были привязаны
в предоставленном IoMap.iom. Предлагаемые имена не выдаются за данные PLC.

## Следующая работа в отдельной копии AS-проекта

1. Создать отдельную ANSI C программу Telemetry, не менять программу
   Communication/датчики. Импортировать br_telemetry_frame.h/.c в неё и
   проверить поддержку stdint.h компилятором AS. При необходимости
   согласовать типы uint8_t/uint32_t/int32_t с B&R USINT/UDINT/DINT
   после проверки разрядности (8/32/32 бит).
2. Добавить перечисленные диагностические BOOL и привязать их через
   I/O Mapping. Не форсировать каналы. Оставить comau_sample_valid FALSE.
3. Формировать snapshot 4 DINT и флагов в одном цикле на основании
   согласованного снимка входных данных. Номер сессии должен меняться при
   перезапуске программы/PLC, увеличивать sequence для каждой новой записи.
   Эталонный код (без сокета):
   ```c
   int32_t raw[4];
   uint8_t packet[BR_TEL_SIZE];
   uint8_t flags = 0;
   raw[0] = (int32_t)comau_j1_raw;
   raw[1] = (int32_t)comau_j2_raw;
   raw[2] = (int32_t)comau_j3_raw;
   raw[3] = (int32_t)comau_j4_raw;
   if (comau_link_ok) flags |= BR_TEL_LINK_OK;
   if (comau_module_ok) flags |= BR_TEL_MODULE_OK;
   /* sample_valid remains unset until producer freshness is proven. */
   /* session and sequence must be maintained by the new task. */
   if (br_tel_encode(packet, session, sequence, flags, raw)) {
       /* Send this exact 32-byte snapshot only. */
   }
   ```
4. Использовать отдельные экземпляры AsUDP UdpOpen/UdpSend/UdpClose.
   Новый исходящий порт PLC предложено 12053, целевой порт ноутбука 12052;
   адреса выбрать явно. У существующего проекта порт 12051 и собственные FUB.
   Не использовать существующий Server_1 буфер или менять его формат.
   Для новых FUB проверить параметры pIfAddr, pHost, pData, datalen,
   обработку ERR_FUB_BUSY, ошибку и закрытие socket по встроенной справке
   именно установленной версии AsUDP. Держать буфер неизменным, пока
   UdpSend находится в BUSY. Перед отправкой следующего кадра завершить
   предыдущую операцию. Не добавлять приём/интерпретацию команд.
5. Частоту передачи задать отдельно от цикла POWERLINK (предложено 10 Гц).
   Способ задания периода/класса задачи согласовать с конфигурацией PLC.
   Не менять время цикла действующих задач.
6. Испытать сначала на имитаторе/отключённом стенде с разрешения, проверять
   диагностику исходящего потока, затем после восстановления POWERLINK
   сравнить raw с TP5. Только при подтверждённом источнике измерений
   проектировать SampleValid и калибровку.

Файлы не отправляют команды приводов, не меняют физические выходы, не
запрограммированы в текущей установке. Существующий PDL laboratory_soft.pdl
не переписывается. Функции AsUDP присутствуют в его B&R-проекте, но
конкретная реализация sender остаётся следующим этапом.

Формат, контрольный вектор и тесты: [этап 2](../docs/rebel_orbit_stage2.md).
