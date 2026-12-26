# mergeniye2026-auv

C++ embedded firmware for the MERGENIYE autonomous underwater vehicle (AUV) targeting STM32F103C / ALACAKART. Runs PID loops for depth (MS5837 pressure sensor) and heading control, drives the thrusters, and streams telemetry over serial at 10 Hz.

## Files

- `MERGENIYE.ino` — Main loop, timers, and sensor/command coordination
- `setupAyarla.ino` — Hardware initialization and startup configuration
- `derinlikAyarla.ino` — Depth measurement via pressure sensor
- `pidAyarla.ino`, `pidGuncelle.ino` — PID tuning parameters and control loop calculations
- `motorAyarla.ino` — Thruster PWM drive functions
- `komutIsleme.ino` — Incoming serial command parser
- `ekrandaGoster.ino` — 10 Hz UI telemetry output
- `ALACAKART_Lib.zip` — Required library bundle
- `MERGENIYE.ino.generic_stm32f103c.bin` — Pre-compiled firmware binary

## Setup

1. Extract and add `ALACAKART_Lib.zip` to your Arduino IDE libraries folder.
2. Open `MERGENIYE.ino`, select the STM32F103C board, then compile and flash.
