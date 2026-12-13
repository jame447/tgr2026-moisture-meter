# pF capacitance meter — ESP32 + LM393

Charge-time instrument built from the parts list of **TESA Top Gun Rally 2026, Track 1**
(ESP32, one LM393, 1 MΩ, 10 kΩ trimpot, 2 kΩ, 10 kΩ, 0.1 µF, push button, 5/10/15/20 pF references).

**Result:** Gold award, 79.53 / 100, rank 12 of 56 teams, 1st on integration (52.8 / 55).
[`docs/score-report.jpg`](docs/score-report.jpg) · [`docs/gold-certificate.jpg`](docs/gold-certificate.jpg)

## How it measures

`GPIO18` drives a 1 MΩ resistor into the unknown capacitor. `Vc` feeds LM393 `IN1−`,
the trimpot sets `Vref ≈ 1.65 V` on `IN1+`. Because LM393 has an open-collector output,
the falling edge (`Vc ≥ Vref`) is the fast, stray-capacitance-insensitive one — so the
comparator runs inverting and `GPIO19` timestamps that edge. Charge time is linear in
capacitance, so one fit converts ns → pF.

## What broke, and what changed

| Symptom | Change | Measured after |
|---|---|---|
| `micros()` gives 1 µs — that is 0.7 pF of quantisation noise at R1 = 1 MΩ | time with the CPU cycle counter at 240 MHz (`4.17 ns` per cycle) | repeat runs agree to `0.00 ns` SD at 20 pF |
| FreeRTOS scheduling and flash-cache misses moved the edge timestamp | sampling inside `portENTER_CRITICAL`, ISR marked `IRAM_ATTR`, 50 % trimmed mean over 128 cycles | per-sample SD `0.043–0.073 ns` |
| Every board has its own stray capacitance, and moving the rig moves the baseline | `CAL` fits t0 + slope over five points and stores both in NVS; `ZERO` re-baselines t0 without a full recalibration | `R² = 0.999050` over the four LCR points |
| Raw reading sat `1.1510 pF` below the competition LCR meter | that fixture offset is a firmware constant, subtracted before the fit | 5 pF read `5.16` before, `6.41` after (LCR `6.41`); all four points inside ±0.02 pF |

Still open: the wet sample (`30.40 pF`) reads `14.718 %` against a `14.3 %` reference —
`2.92 %` error and half a point of the 25. The fit bends at the top of the range.

## Calibration data

[`data/calibration.csv`](data/calibration.csv) — nominal vs. LCR vs. raw vs. calibrated.
[`data/samples.csv`](data/samples.csv) — five runs per sample, SD, relative error, RMSE.

```
t0     = 8099.33 ns      (open circuit)
slope  = 0.00137724 pF/ns (726.09 ns/pF, 4-point OLS on LCR Cp)
offset = 1.1510 pF       (LCR fixture)
deadband = 600 ns        (below t0 + 600 ns → report 0.00 pF)
timeout  = 8000 µs
```

## Pinout

| Signal | ESP32 | Connection |
|---|---|---|
| `PIN_CHARGE` | GPIO 18 | → R1 1 MΩ → node Vc → LM393 pin 2 (IN1−) |
| `PIN_COMP_OUT` | GPIO 19 | ← LM393 pin 1 (OUT1) + 2 kΩ pull-up to 3.3 V |
| `Vref` | — | 10 kΩ trimpot wiper → LM393 pin 3 (IN1+), ≈ 1.65 V |
| `PIN_BUTTON` | GPIO 23 | button to GND, 0.1 µF across it; short press = measure, ≥ 2.5 s = ZERO |
| `PIN_LED` | GPIO 2 | 200 ms blink per accepted reading (rule 3.4) |

## Build

Arduino IDE, ESP32 core, board = ESP32 DevKit V1. Set `TEAM_ID`, flash, open serial at
9600, type `CAL`, then step through 0 / 5 / 10 / 15 / 20 pF and `DONE`. Constants land in
NVS, so a power cycle keeps them.

![schematic](docs/schematic.svg)
