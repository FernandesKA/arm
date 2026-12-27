# STM32F411 Bare-Metal Servo & Stepper Controller

Прошивка для STM32F411CEU6 (Cortex-M4, 512 КБ Flash / 128 КБ RAM) на STM32 HAL:
управление 4 сервоприводами (50 Гц PWM, TIM1) и 4-фазным униполярным шаговым
двигателем через драйвер ULN2003AN (PA0–PA3), бинарный UART-протокол с CRC16,
калибровками, траекториями, телеметрией, watchdog и Python-GUI.

## Возможности

- 4 канала сервоприводов: TIM1 CH1–CH4 на PA8–PA11, 50 Гц, импульс 500–2500 мкс.
- S-образный (квинтический) профиль движения с ограничением ускорения и рывка,
  дробные градусы и ШИМ-разрешение 1 мкс (~0.09°).
- Неблокирующий планировщик движения в прерывании TIM3 1 кГц (приоритет выше UART).
- Плавная остановка по command timeout и отдельный hard watchdog с аварийным
  отключением ШИМ (e-stop).
- Ограничение числа одновременно движущихся каналов (нагрузка/ток).
- Шаговый двигатель через ULN2003AN: полушаговый режим, неблокирующее
  позиционирование в полушагах/градусах, регулировка скорости и разгон/торможение
  (время разгона `STEPPER_ACCEL_TIME_MS = 120 мс`).
- Калибровка каждого сервоканала (min/center/max) с сохранением во Flash
  (сектор 7, `0x08060000`), поддержка старых данных v1/v2/v3. В blob v4
  `SAVE_CONFIG` также сохраняет таймауты, лимит активных каналов, скорость
  шаговика, лимиты, `steps_per_rev`, флаг восстановления позиции и саму позицию
  шаговика.
- Программные лимиты хода шаговика в градусах, настройка `steps_per_rev` и
  опциональное сохранение/восстановление позиции шаговика после перезагрузки.
- Диагностика (`GET_DIAG`): причина последнего сброса, счётчики CRC-ошибок,
  переполнений RX/TX, command timeout, watchdog и e-stop.
- Индикация на встроенном PC13 LED (active-low, Black Pill): 1 Гц heartbeat —
  простой, постоянно горит — движение/траектория, 10 Гц — self-test, 2 Гц —
  link timeout, 5 Гц — e-stop/watchdog.
- Траектории: очередь до 16 точек, квинтическое сглаживание между точками.
- Автоматический self-test при старте: сервы CH4 → CH1 через калиброванный
  диапазон, затем шаговик на 256 полушагов вперёд и обратно в 0 с последующим
  обесточиванием катушек (`STEPPER_SELF_TEST_HALF_STEPS` в `stepper.h`).
- Бинарный протокол v2: CRC16-CCITT-FALSE, sequence number, кэш ответов и
  повторная отправка без повторного выполнения команды.
- USART1 RX/TX через DMA: RX — циклический буфер + IDLE line, TX — DMA из
  кольцевого буфера; при переполнении TX кольца выставляется флаг 0x80 в
  `GET_STATUS` и растёт счётчик в `GET_DIAG`.
- Кольцевой журнал событий (32 записи): загрузка, self-test, timeout, watchdog,
  e-stop, калибровка/конфиг, zero шаговика, STOP; выгрузка через
  `GET_EVENT_COUNT`/`GET_EVENT`/`CLEAR_EVENTS` (кнопка Events и CLI `events`).
- Hardware IWDG (LSI/128, reload 4095, ~16 с).
- Python/Tkinter GUI для управления, калибровки, траекторий и шаговика.

## Тактирование

- HSE 25 МГц → PLL: `PLLM=25, PLLN=192, PLLP=2, PLLQ=4`.
- SYSCLK/HCLK = 96 МГц, APB1 = 48 МГц, APB2 = 96 МГц, Flash latency 3 WS.
- TIM1 и TIM3 тактируются от APB2/APB1 timer clock (96 МГц); предделители
  вычисляются в коде из фактической частоты, чтобы всегда получать 1 МГц тик
  (1 мкс) для PWM и 1 кГц для планировщика.

## Подключение

### UART (управление с ПК)

USART1, 115200 8N1, 3.3 В логика:

| STM32 | USB-UART адаптер |
|---|---|
| PA15 (USART1_TX) | RX |
| PB3 (USART1_RX) | TX |
| GND | GND |

### Сервы (TIM1)

| STM32 | Сигнал сервы |
|---|---|
| PA8 | CH1 (сигнал) |
| PA9 | CH2 (сигнал) |
| PA10 | CH3 (сигнал) |
| PA11 | CH4 (сигнал) |

Питание серв — от отдельного источника 5 В; земля источника и GND STM32 должны
быть соединены.

### Шаговый двигатель (ULN2003AN, 5-проводной, например 28BYJ-48)

| STM32 | ULN2003AN |
|---|---|
| PA0 | IN1 |
| PA1 | IN2 |
| PA2 | IN3 |
| PA3 | IN4 |
| GND | GND (−) |
| — | VCC/+5 В от внешнего БП |

- 5-проводной мотор подключается в 5-пиновый разъём платы ULN2003, **не**
  напрямую к STM32.
- Красный провод мотора — на общий «+» (средний пин разъёма).
- Питание мотора — отдельные 5 В (0.5–1 А); земля общая с STM32.
- PA0–PA3 не конфликтуют с TIM1 (PA8–PA11), UART1 (PA15/PB3), SWD (PA13/PA14)
  и PC13.
- Позиция считается в полушагах от нуля при включении (или `STEPPER_SET_ZERO`);
  для 28BYJ-48 ~4096 полушагов на оборот выходного вала
  (`STEPPER_HALF_STEPS_PER_REV` в `Core/Inc/stepper.h`).
- Если вращается в другую сторону — поменяйте местами две фазы на разъёме или
  задавайте отрицательные полушаги.
- В конце хода катушки остаются под током (удержание). `STEPPER_STOP` или
  `STEPPER_ENABLE(0)` обесточивают двигатель.

### Отладка/прошивка

- SWD: PA13 (SWDIO), PA14 (SWCLK), GND, 3.3 В — ST-Link/V2 (`0483:3748`).
- PC13 — пользовательский светодиод/GPIO.

## Сборка

Требуется distro-тулчейн `/usr/bin/arm-none-eabi-gcc` с newlib-nano (Xilinx-версия
из PATH не подходит — нет `libg_nano`/`libc_nano`).

```sh
PATH=/usr/bin:/bin cmake --preset Debug
PATH=/usr/bin:/bin cmake --build --preset Debug      # build/Debug/arm.elf

PATH=/usr/bin:/bin cmake --preset Release
PATH=/usr/bin:/bin cmake --build --preset Release    # build/Release/arm.elf
```

Используйте именно пресеты Debug/Release; не переиспользуйте корневой `build/`,
сконфигурированный под host-компилятор.

## Тесты

Host unit-тесты (не требуют STM32):

```sh
./tests/run_tests.sh
```

Скрипт компилирует `/usr/bin/cc`:
- `tests/test_servo_logic.c` + `Core/Src/servo_logic.c` — CRC16, отображение
  углов, градусы↔полушаги, S-кривая (симметрия/отсутствие overshoot), профиль
  разгона шаговика;
- `tests/test_protocol.c` + `Core/Src/servo_protocol.c` со стабами HAL
  (`tests/stubs/`) и моками UART/Servo/Stepper/EventLog — валидные/битые кадры,
  кэш sequence, ошибки длины/канала/угла, busy/e-stop, флаги TX overflow,
  лимиты шаговика, события, диагностика, stress-тест 200 команд/100 статусов;
- Python-тесты `tests/test_proto.py` (кадры, CRC, парсер CLI).

Сборка host-тестов идёт в `build/host-tests/`.

## Прошивка

Прошивка разделена на две части:
- `bootloader.elf` — загрузчик в секторах 0–1 (`0x08000000..0x08007FFF`, ~2.5 КБ);
- `arm.elf` — приложение в секторах 2–6 (`0x08008000..0x0805FFFF`, до 352 КБ).

Первичная прошивка через ST-Link (загрузчик + приложение):

```sh
openocd -f openocd.cfg -c "program build/Debug/bootloader.elf verify reset exit"
openocd -f openocd.cfg -c "program build/Debug/arm.elf verify reset exit"
```

Обновление приложения по UART (OTA) без ST-Link — через CLI:

```sh
python3 tools/servo_cli.py -p /dev/ttyUSB0 ota build/Debug/arm.bin
```

(`arm.bin` можно получить: `arm-none-eabi-objcopy -O binary build/Debug/arm.elf build/Debug/arm.bin`).
Команда `OTA_ENTER` (0x29) записывает magic в RTC BKP0R и перезагружает МК в
загрузчик; загрузчик стирает сектора 2–6, принимает образ чанками по 12 байт,
проверяет CRC32 и возвращает управление приложению. Загрузчик использует
HSI 16 МГц и USART1 PA15/PB3, 115200 8N1.

Отладка: `openocd -f openocd.cfg`, затем `/usr/bin/arm-none-eabi-gdb build/Debug/arm.elf`,
`target extended-remote :3333`. В VS Code настроены "Debug (OpenOCD + ST-Link)",
"Attach" и задачи сборки/прошивки.

## GUI

```sh
python3 -m pip install pyserial
python3 tools/servo_gui.py
```

Возможности GUI: выбор порта и подключение, ползунки серв 0–180°, STOP/E-STOP/
Clear E-STOP, статус, Diag (диагностика/причина сброса/счётчики) и версия,
скорость, телеметрия, калибровка (обычный режим и
wizard через Calibration mode), траектории (очередь, сохранение/загрузка JSON),
панель шаговика (Move в градусах и полушагах, Set 0° — калибровка нуля по
текущему положению, Status, Stop/release, Enable/Disable, скорость мс/полушаг,
лимиты/шаги на оборот/restore; шкала с лимитами и маркерами позиции/цели),
график телеметрии (текущие позиции сплошными линиями, цели пунктиром, флаги),
окно Settings (таймауты, load limit, диагностика, пресеты шаговика, события).
GUI раз в секунду отправляет keepalive `PING`, чтобы длительное движение не
прерывалось command timeout.

### Виртуальное устройство

`tools/servo_sim.py` поднимает виртуальный контроллер на PTY (протокол v2:
статус, цели, скорости, калибровка, шаговик, лимиты, события, диагностика,
сцены, телеметрия). Можно подключать GUI/CLI без железа:

```sh
python3 tools/servo_sim.py --link /tmp/servo_sim
python3 tools/servo_gui.py    # выбрать порт /tmp/servo_sim
```

### CLI

`tools/servo_cli.py` — консольный клиент протокола для скриптов и автоматизации
(требует `pyserial`):

```sh
python3 tools/servo_cli.py -p /dev/ttyUSB0 ping
python3 tools/servo_cli.py -p /dev/ttyUSB0 status
python3 tools/servo_cli.py -p /dev/ttyUSB0 target 1 90
python3 tools/servo_cli.py -p /dev/ttyUSB0 stepper-speed 5
python3 tools/servo_cli.py -p /dev/ttyUSB0 stepper-zero
python3 tools/servo_cli.py -p /dev/ttyUSB0 stepper-deg 90 --wait
python3 tools/servo_cli.py -p /dev/ttyUSB0 stepper-angle
python3 tools/servo_cli.py -p /dev/ttyUSB0 stepper-limits -90 90
python3 tools/servo_cli.py -p /dev/ttyUSB0 stepper-steps-per-rev 4096
python3 tools/servo_cli.py -p /dev/ttyUSB0 stepper-restore 1
python3 tools/servo_cli.py -p /dev/ttyUSB0 stepper-config
python3 tools/servo_cli.py -p /dev/ttyUSB0 diag
python3 tools/servo_cli.py -p /dev/ttyUSB0 events
python3 tools/servo_cli.py -p /dev/ttyUSB0 clear-events
python3 tools/servo_cli.py -p /dev/ttyUSB0 fault
python3 tools/servo_cli.py -p /dev/ttyUSB0 perf
python3 tools/servo_cli.py -p /dev/ttyUSB0 scene-set 0 90 45 135 90 0
python3 tools/servo_cli.py -p /dev/ttyUSB0 scene-apply 0
python3 tools/servo_cli.py -p /dev/ttyUSB0 traj-start --loops 3
python3 tools/servo_cli.py -p /dev/ttyUSB0 save
```

`--wait` у `stepper-deg`/`stepper-steps` опрашивает статус и поддерживает связь,
пока шаговик не доедет до цели. Полный список команд: `python3 tools/servo_cli.py -h`.

Калибровка нуля шаговика: подведите вал в нужное механическое положение и
нажмите **Set 0°** (`STEPPER_SET_ZERO`) — текущая позиция станет 0°; команды в
градусах считаются от неё (4096 полушагов = 360° для 28BYJ-48). Абсолютного
энкодера у мотора нет, поэтому после перезагрузки отсчёт снова начинается с 0°
в позиции включения — при необходимости откалибруйте ноль заново.

## Протокол UART

Кадр (protocol v2):

```
[0] 0xAA  sync0
[1] 0x55  sync1
[2] command
[3] payload length (0..16)
[4] sequence number (эхо в ответе, повторы не выполняются дважды)
[5..5+len-1] payload
[5+len] CRC16-CCITT-FALSE lo
[6+len] CRC16-CCITT-FALSE hi
```

CRC считается по `command, length, sequence, payload`. Ответ: `command | 0x80`,
тот же `sequence`. Несколько байт больше одного байта — little-endian.

### Команды

| Код | Команда | Payload → ответ |
|---|---|---|
| 0x01 | SET_TARGET | `[ch 1..4, angle 0..180]` → `[status]` |
| 0x02 | GET_TARGET | `[ch]` → `[status, ch, target]` |
| 0x03 | PING | `[]` → `[status]` |
| 0x04 | GET_STATUS | `[]` → `[status, flags, cur[4], target[4]]` |
| 0x05 | STOP | `[]` → `[status]` |
| 0x06 | EMERGENCY_STOP | `[]` → `[status]` |
| 0x07 | CLEAR_ESTOP | `[]` → `[status]` |
| 0x08 | SET_SPEED | `[ch, period_lo, period_hi]` (мс на градус) → `[status]` |
| 0x09 | GET_SPEED | `[ch]` → `[status, ch, period_lo, period_hi]` |
| 0x0A | SET_CALIBRATION | `[ch, min, max, center]` → `[status]` |
| 0x0B | GET_CALIBRATION | `[ch]` → `[status, ch, min, max, center]` |
| 0x0C | SET_CAL_MODE | `[enable 0/1]` → `[status]` |
| 0x0D | GET_VERSION | `[]` → `[status, proto, major, minor, patch, channels]` |
| 0x0E | MOVE_ALL | `[ch1, ch2, ch3, ch4]` → `[status]` |
| 0x0F | RESET_CALIBRATION | `[ch 0..4]` (0 = все) → `[status]` |
| 0x10 | TRAJ_POINT | `[dur_lo, dur_hi, ch1..ch4]` → `[status]` |
| 0x11 | TRAJ_START | `[]` → `[status]` |
| 0x12 | TRAJ_CLEAR | `[]` → `[status]` |
| 0x13 | SET_TELEMETRY | `[interval_lo, interval_hi]` (0 = выкл) → `[status]` |
| 0x14 | SAVE_CONFIG | `[]` → `[status]` |
| 0x15 | SET_WATCHDOG | `[cmd_to_lo, cmd_to_hi, wd_to_lo, wd_to_hi]` → `[status]` |
| 0x16 | GET_WATCHDOG | `[]` → `[status, cmd_to_lo, cmd_to_hi, wd_to_lo, wd_to_hi]` |
| 0x17 | SET_LOAD_LIMIT | `[max_active_channels 1..4]` → `[status]` |
| 0x18 | GET_LOAD_LIMIT | `[]` → `[status, max_active_channels]` |
| 0x19 | STEPPER_TARGET | `[pos int32 LE, полушаги]` → `[status]` |
| 0x1A | STEPPER_GET_STATUS | `[]` → `[status, busy, enabled, pos i32, target i32, period u16]` |
| 0x1B | STEPPER_SET_SPEED | `[period_ms u16, 1..1000]` → `[status]` |
| 0x1C | STEPPER_STOP | `[]` → `[status]` |
| 0x1D | STEPPER_ENABLE | `[enable 0/1]` → `[status]` |
| 0x1E | STEPPER_SET_ZERO | `[]` → `[status]` (текущая позиция = 0°, калибровка нуля) |
| 0x1F | STEPPER_TARGET_DEG | `[angle int32 LE, миллиградусы]` (90° = 90000) → `[status]` |
| 0x20 | STEPPER_GET_ANGLE | `[]` → `[status, pos i32 мград, target i32 мград, steps_per_rev u16]` |
| 0x21 | GET_DIAG | `[]` → `[status, reset_cause, crc_err u16, rx_ovf u16, tx_drop u16, link_to u16, wd_trips u16, estops u16]` |
| 0x22 | STEPPER_SET_LIMITS | `[min_mdeg i32, max_mdeg i32]` → `[status]` |
| 0x23 | STEPPER_SET_STEPS_PER_REV | `[steps_per_rev u16]` → `[status]` |
| 0x24 | STEPPER_SET_RESTORE | `[enable 0/1]` → `[status]` |
| 0x25 | STEPPER_GET_CONFIG | `[]` → `[status, steps_per_rev u16, min_mdeg i32, max_mdeg i32, restore]` |
| 0x26 | GET_EVENT_COUNT | `[]` → `[status, count u16]` |
| 0x27 | GET_EVENT | `[index u16]` → `[status, index u16, tick u32, type, arg0, arg1]` |
| 0x28 | CLEAR_EVENTS | `[]` → `[status]` |
| 0x29 | OTA_ENTER | `[]` → `[status]`, перезагрузка в загрузчик |
| 0x2A | SCENE_SET | `[slot 0..3, ch1..4, stepper_mdeg i32]` → `[status]` |
| 0x2B | SCENE_GET | `[slot]` → `[status, slot, ch1..4, stepper_mdeg i32]` |
| 0x2C | SCENE_APPLY | `[slot]` → `[status]` |
| 0x2D | GET_FAULT | `[]` → `[status, valid, pc u32, cfsr u32, bfar u32]` |
| 0x2E | GET_PERF | `[]` → `[status, stack_used u16, cpu_load_permille u16, uptime_s u32]` |

### Статусы

| Код | Значение |
|---|---|
| 0x00 | OK |
| 0x01 | INVALID_CMD |
| 0x02 | INVALID_LENGTH |
| 0x03 | INVALID_CHANNEL |
| 0x04 | INVALID_ANGLE |
| 0x05 | BUSY (self-test/траектория/движение) |
| 0x06 | EMERGENCY_STOP_ACTIVE |
| 0x07 | FLASH_ERROR |
| 0x08 | INVALID_CALIBRATION |
| 0x09 | INVALID_SPEED |
| 0x0A | TRAJECTORY_EMPTY |
| 0x0B | TRAJECTORY_FULL |
| 0x0C | INVALID_VALUE |

### Флаги GET_STATUS

| Бит | Значение |
|---|---|
| 0x01 | self-test выполняется |
| 0x02 | e-stop активен |
| 0x04 | command timeout (link timeout) |
| 0x08 | PWM отключён |
| 0x10 | калибровка загружена по умолчанию (Flash пуст/невалиден) |
| 0x20 | режим калибровки (сырые 0..180) |
| 0x40 | communication watchdog сработал (hard e-stop) |

### Логика движения и безопасности

- `SET_SPEED period_ms` — миллисекунд на 1° (`1..1000`, по умолчанию 5);
  максимальная скорость = `1000 / period_ms` °/с. S-кривая: время разгона
  `SERVO_ACCEL_TIME_MS = 150 мс`, время нарастания ускорения
  `SERVO_JERK_TIME_MS = 50 мс` (`Core/Inc/tim.h`).
- Нормальный режим: логический угол 0..180 раскладывается на калиброванные
  `[min, center, max]` (0 → min, 90 → center, 180 → max).
- Режим калибровки: целевой угол — сырой 0..180 без калибровки.
- Command timeout (по умолчанию 3000 мс): при отсутствии валидных кадров сервы
  плавно тормозятся, шаговик останавливается и обесточивается, выставляется
  флаг 0x04. Выход — любой валидный кадр.
- Hard watchdog (по умолчанию 10000 мс, отдельно от command timeout): аварийное
  отключение ШИМ/катушек, флаги 0x02/0x08/0x40; снимается только `CLEAR_ESTOP`.
  Оба таймаута настраиваются `SET_WATCHDOG`; 0 отключает соответствующий этап,
  ненулевое значение — не менее 100 мс.
- `SET_LOAD_LIMIT` ограничивает число одновременно движущихся сервоканалов
  (`1..4`, по умолчанию 1); уже начавшее движение завершается.
- IWDG обновляется в основном цикле; зависание main loop приводит к сбросу МК.

## Структура проекта

```
Core/Inc, Core/Src       CubeMX-сгенерированные файлы + пользовательский код
  main.c                 SystemClock_Config (HSE/PLL 96 МГц), main loop
  tim.c / tim.h          TIM1 PWM, TIM3 1 кГц планировщик, сервологика,
                         S-кривая, калибровка/Flash, траектории, таймауты
  stepper.c / stepper.h  драйвер шаговика ULN2003AN (PA0–PA3)
  servo_protocol.c/.h    парсер/диспетчер бинарного протокола v2
  servo_logic.c/.h       чистые функции: CRC16, отображение углов, градусы↔шаги
  usart.c                USART1 115200, ring-буферы RX/TX, прерывания
  gpio.c, stm32f4xx_it.c HAL MSP/IRQ (TIM3_IRQHandler в tim.c)
Drivers/                 STM32F4 HAL/CMSIS
tools/servo_gui.py       Tkinter GUI
tools/servo_cli.py       CLI-клиент протокола
tests/                   host unit-тесты и tests/run_tests.sh
arm.ioc                  проект CubeMX (тактирование, пины, TIM1, USART1)
CMakeLists.txt           корневой CMake (stepper.c и servo_protocol.c добавлены)
```

Важно: в сгенерированных CubeMX файлах пользовательский код должен оставаться
внутри блоков `/* USER CODE BEGIN ... */` / `/* USER CODE END ... */`, иначе он
потеряется при регенерации. `stepper.c`/`servo_protocol.c` — ручные файлы,
подключены в корневом `CMakeLists.txt`.

## Версия

- Протокол: v2
- Прошивка: 0.11.0
- Загрузчик: 1.0.0 (bootloader, 0x08000000, 32 КБ)
