# CoolLoop test results

| ID | Requirement | Target | Measured | Result | Date |
| --- | --- | --- | --- | --- | --- |
| FR-1 | LM35 sampled by a timer-triggered ADC and averaged | 1 kHz ± 0.1 %; 10 Hz update | 1000.01 Hz sampling, 10.0001 Hz update (17970 ticks against the PC clock) | Pass | 28.12.2026 |
| FR-2 | Air temperature measurement | ±1.0 °C from 15 to 60 °C; 0.1 °C resolution |  | to do: accuracy |  |
| FR-3 | Fan PWM generation | 25 kHz ± 1 %; duty step ≤ 0.1 % |  | to do: pwm |  |
| FR-4 | Fan speed from the tachometer | 300–1800 rpm; ±2 % |  | to do: speed |  |
| FR-5 | Closed-loop speed control | Error ≤ ±3 % (500–1700 rpm); 600→1500 rpm within ±5 % in ≤ 8 s; overshoot ≤ 10 % | 600→1500 rpm: within ±5 % after 4.1 s (±3 % after 4.4 s), overshoot 2.3 %; mean error at most 0.07 % at 500, 800, 1100, 1400, 1700 rpm (18 s each) | Pass | 28.12.2026 |
| FR-6 | AUTO fan curve | Starts at T_on, off below T_on − 2 °C; 500 rpm at T_on, 1700 rpm at T_on + 15 °C; T_on 25–40 °C in 0.5 °C steps |  | to do: start, curve, stop, range |  |
| FR-7 | Stall alarm with 100 % duty | Detection ≤ 2.0 s; recovery ≤ 5 s |  | to do: stall |  |
| FR-8 | LCD and encoder interface | LCD refresh 5 Hz; MANUAL 500–1700 rpm in 50 rpm steps |  | to do: lcd, encoder |  |
| FR-9 | UART frames with CRC-16 | 10 frames/s at 115,200 bit/s; corrupted frames rejected | 10.00 frames/s; 100 of 100 valid commands acknowledged; 100 of 100 corrupted frames rejected (firmware counter +100) | Pass | 28.12.2026 |
| FR-10 | Over-temperature and sensor-fault alarms | OVT at ≥ 60 °C within 1 s, clears at 58 °C; sensor fault flagged ≤ 2 s |  | to do: overtemp, sensor |  |
| FR-11 | PC tool | CSV 10 rows/s; plot ≥ 2 Hz; automated step test | 10.00 CSV rows/s; automated step test, 141 rows | to do: plot | 28.12.2026 |
| NFR-1 | Control-loop period | 100 ms ± 1 ms | 99.995 to 100.005 ms over 17970 ticks (1 µs MCU counter) | Pass | 28.12.2026 |
| NFR-2 | LCD update after an input | ≤ 100 ms |  | to do: latency |  |
| NFR-3 | Average MCU current, AUTO mode | ≤ 12 mA |  | to do: current |  |
| NFR-4 | 12 V rail current | ≤ 20 mA in STANDBY; ≤ 150 mA at full speed |  | to do: standby, full |  |
| NFR-5 | Size and mass without the adapter | ≤ 250 × 200 × 150 mm; ≤ 700 g |  | to do: size |  |
| NFR-6 | Total cost with VAT and shipping | ≤ 3,000 TL |  | to do: cost |  |
| NFR-7 | Fail-safe in reset; watchdog recovery | ≥ 1500 rpm within 5 s of reset; normal operation ≤ 6 s after a hang |  | to do: reset, watchdog |  |
| NFR-8 | 30 min continuous run | 0 resets; 0 missed ticks; frame loss ≤ 0.1 % | 30 min: 0 resets, 0 missed ticks, 0 of 19799 frames lost | Pass | 28.12.2026 |

## Additional features (beyond the proposal)

| ID | Feature | Target | Measured | Result | Date |
| --- | --- | --- | --- | --- | --- |
| X-1 | Learns the connected fan by itself | ≤ 120 s; then speed error ≤ ±3 % | 375 to 2001 rpm learned in 101 s; starts at 11 % duty, keeps turning down to 7 %; mean error at most 0.25 % at 600, 1000, 1500 rpm | Pass | 28.12.2026 |
| X-2 | Blocked-airflow warning without an airflow sensor | Within 15 s; clears when the path is free | outlet covered at 1500 rpm: duty +23.1 points; warning at most 10.6 s after covering, cleared 9.2 s after opening (3 trials) | Pass | 28.12.2026 |
| X-3 | Names the cause of a fan fault | NO 12V, NO FAN and TACH WIRE told apart within 10 s |  | to do: 12v, fan, tach |  |
| X-4 | Backup temperature sensor inside the MCU | AUTO continues after the alarm is acknowledged; within ±3 °C |  | to do: backup |  |
