# CoolLoop

Temperature-adaptive closed-loop fan controller on a NUCLEO-F411RE.
EEE 461 Embedded System Design, İzmir University of Economics, fall 2026.
Team: Utku Bilir, Doğan İlhan, Arda Barut.

An LM35 measures the air temperature, a linear fan curve turns it into a speed target, and a PI controller holds a
12 V 4-wire PWM fan at that speed using its tachometer. A 16×2 LCD, a rotary encoder and a buzzer form the local
interface. A Python tool on the PC plots, logs, sends commands and runs the requirement tests.

Beyond holding a speed, the controller learns the connected fan and diagnoses its own faults:

- **Self-calibration.** Hold the blue button for 2 s (or press *Learn fan* on the PC). In about 100 seconds the board measures
  speed and current at eight duty values and finds the lowest duty at which the fan keeps turning and starts. The result is
  stored in flash and replaces the feed-forward table.
- **Blocked airflow without an airflow sensor.** At a given speed, the needed duty and current depend on the air path. The
  board compares both with the learned values and warns when either stays off by more than the limit for 3 s.
- **Cause of a fan fault.** Supply voltage, current and speed together tell `NO 12V`, `NO FAN`, `TACH WIRE` and `JAMMED` apart.
  This needs the optional current module and is not tested on the board yet.
- **Backup temperature sensor.** While the LM35 works, the board learns its offset to the sensor inside the MCU. If the LM35
  fails, the alarm sounds and the fan runs at full speed; pressing the knob continues in AUTO on the internal sensor
  (shown as `*` on the LCD).

Comparing speed with duty to detect a blockage is a known method, for example US patent 11,614,782.

```mermaid
stateDiagram-v2
    [*] --> INIT
    INIT --> AUTO: fan test done, T at or above T_on
    INIT --> STANDBY: fan test done, T below T_on
    AUTO --> STANDBY: T below T_on − 2 °C
    STANDBY --> AUTO: T at or above T_on
    AUTO --> MANUAL: knob pressed or PC
    STANDBY --> MANUAL: knob pressed or PC
    MANUAL --> AUTO: knob pressed or PC
    AUTO --> FAULT: any fault
    FAULT --> AUTO: all faults cleared, or sensor fault acknowledged (backup sensor)
    AUTO --> LEARN: blue button held 2 s or PC
    LEARN --> AUTO: done or stopped
```

FAULT is entered from every state (sensor fault, over-temperature, fan stopped) and drives the fan at 100 % duty.
While the MCU is in reset, the fan's own pull-up on the PWM line keeps it at full speed.

## Wiring

| Signal | Nucleo pin | MCU pin and peripheral | Connected to |
| --- | --- | --- | --- |
| Temperature | A0 | PA0, ADC1_IN0 (TIM3 trigger, DMA2 Stream 0) | LM35 OUT, 100 kΩ to GND |
| Fan PWM, 25 kHz | D10 | PB6, TIM4_CH1, open-drain | fan pin 4 |
| Fan tachometer | D6 | PB10, TIM2_CH3 capture, 1 MHz | fan pin 3, 10 kΩ to 3.3 V |
| Encoder A, B, button | D7, D8, D2 | PA8, PA9 (TIM1 encoder mode), PA10 | encoder S2, S1, Key |
| LCD | D15, D14 | PB8 SCL, PB9 SDA, I2C1, 100 kHz | PCF8574 backpack, address 0x27 |
| Fan supply monitor (optional) | D15, D14 | same I2C bus | INA219, INA226 or INA3221 module, address 0x40, 0.1 Ω shunt, 5 V supply |
| Buzzer (passive) | D9 | PC7, TIM3_CH2, 1 kHz | buzzer I/O |
| Measuring input | A1 | PA1, TIM5 PWM input, 84 MHz | free; used only by the tests |
| 100 ms test pin | D4 | PB5 | free; toggles on every control tick |

The 12 V adapter feeds only the fan: jack + to VIN+ of the monitor, VIN− to fan pin 2 (without the monitor, jack + goes
straight to fan pin 2). All grounds are common, and 12 V never enters the breadboard.

## Firmware

STM32Cube HAL and CubeMX start-up code, no RTOS. `main.c` only calls `app_init()` and `app_loop()`.

| Module | Job |
| --- | --- |
| `app` | start-up, cooperative scheduler, LCD screens, encoder and buttons |
| `temp` | 1 kHz sampling, 100-sample average, supply correction with VREFINT, low-pass filter, sensor fault |
| `fsm` | states, fan curve, limits |
| `control` | PI with feed-forward and slew limit, stall detection |
| `fan` | PWM duty, tachometer period (median of three revolutions) |
| `learn`, `curve` | measuring the connected fan; its duty, speed and current table in flash |
| `power` | supply voltage and fan current over I2C; detects which module is fitted |
| `diag` | cause of a fan fault, airflow warning |
| `alarm` | buzzer patterns, mute |
| `lcd` | HD44780 over PCF8574; sends only changed characters |
| `proto`, `comm` | CRC-16 frames, commands, telemetry, diagnostics |
| `supervisor` | watchdog refresh only when every task has run, Sleep, CPU load, reset cause |
| `probe` | frequency and duty of the signal on A1, on request |

| Task | Period | Trigger |
| --- | --- | --- |
| Control and telemetry | 100 ms | ADC buffer full (DMA2 Stream 0) |
| Encoder and buttons | 20 ms | SysTick scheduler |
| Alarm | 50 ms | SysTick scheduler |
| LCD | 200 ms, and at once after an input | SysTick scheduler |
| Supply voltage and current | 200 ms | SysTick scheduler |
| Health packet | 500 ms | SysTick scheduler |
| Diagnostics | 1 s | SysTick scheduler |

Build and flash: open the folder in STM32CubeIDE, Build, Run. Set `TELEMETRY_TEXT` to 1 in `comm.c` to get readable
lines in a terminal (115200 8N1) instead of binary frames.

## PC tool

```
python -m pip install -r pc_tool/requirements.txt
python pc_tool/coolloop.py            # live plot, commands, step test, watchdog test, CSV log
python pc_tool/coolloop_test.py       # guided requirement tests, writes pc_tool/results/RESULTS.md
```

`coolloop.py --replay <csv>` plays a recorded run without the board.

## Tests

```
make -C tests all board               # firmware modules and the whole firmware on a virtual board (Linux, gcc)
cd pc_tool && python -m unittest test_coolloop
```

The virtual board (`tests/stub/sim.c`) runs the unmodified C modules against models of the fan, the LM35, the LCD
controller, the serial line and the watchdog. GitHub Actions runs both commands on every push.

## Serial protocol

115200 bit/s, 8N1, little-endian: `0xA5 | LEN | TYPE | SEQ | payload | CRC-16`
(CRC-16/CCITT-FALSE over LEN to payload). Frames with a wrong CRC are dropped; the PC repeats a command up to three
times until it is acknowledged.

| Type | Direction | Payload |
| --- | --- | --- |
| 0x01 telemetry, 10 Hz | board to PC | state u8, faults u8, temperature i16 (0.01 °C), T_on u8 (0.5 °C), flags u8, target u16, speed u16 (rpm), duty u16 (0.1 %), VDDA u16 (mV) |
| 0x02 diagnostics, 1 Hz | board to PC | ticks u32, missed ticks u16, reset cause u8, LCD refreshes u8, shortest and longest period i16 (µs from 100 ms), longest loop pass u16 (µs), CPU load u16 (0.1 %), input-to-LCD delay u16 (0.1 ms), A0 u16 (0.1 mV), ripple u16 (0.1 mV), spread u16 (0.01 °C), rejected frames u16, stall detection u16 (ms), version u16 |
| 0x03 measurement | board to PC | periods u32, sum, shortest, longest and total high time u32 (84 MHz ticks) |
| 0x04 health, 2 Hz | board to PC | supply u16 (mV), fan current u16 (0.1 mA), MCU temperature i16, backup estimate i16 (0.01 °C), diagnosis u8, flags u8, learned duty u16 (0.1 %), learned current u16 (0.1 mA), duty difference i16 (0.01 points), current difference i16 (0.1 %), learning progress u8 (%), learning result u8 |
| 0x05 fan curve | board to PC | part 0: eight duties u8 (%), eight speeds u16; part 1: eight currents u16 (0.1 mA), learned u8, stop, start, duty limit, current limit u16 (0.1 %) |
| 0x10 set mode | PC to board | 0 AUTO, 1 MANUAL |
| 0x11 set speed | PC to board | u16, 500 to 1700 rpm (MANUAL) |
| 0x12 set T_on | PC to board | u16, 0.1 °C, 25.0 to 40.0 in steps of 0.5 |
| 0x13 set gains | PC to board | Kp × 1000 u16, Ki × 1000 u16 |
| 0x14 test hang | PC to board | none; blocks the main loop so that the watchdog resets the board |
| 0x15 fixed duty | PC to board | u16, 0.1 %; 0xFFFF returns to the PI controller (MANUAL) |
| 0x16 measure A1 | PC to board | filter u8 (0 to 15), window u16 (ms) |
| 0x17 learn | PC to board | 0 stop, 1 start, 2 send the curve, 3 back to the default table |
| 0x18 airflow limits | PC to board | duty difference u16 (0.1 points), current difference u16 (0.1 %); stored in flash |
| 0x7F acknowledge | board to PC | command type, command SEQ, result (0 OK, 1 length, 2 value, 3 state, 4 unknown) |

Telemetry flags: bit 0 alarm sounding, bit 1 encoder button released, bit 2 LCD not answering, bit 3 fixed duty,
bit 4 started by a watchdog reset, bit 5 temperature from the backup sensor. Diagnosis: 0 OK, 1 NO 12V, 2 NO FAN,
3 TACH WIRE, 4 JAMMED, 5 FAN (cause not known), 6 AIRFLOW.
