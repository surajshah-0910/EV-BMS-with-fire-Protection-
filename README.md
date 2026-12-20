# EV Battery Management System with Charge Monitor and Fire Protection

Arduino-based BMS for a 4S Li-ion EV battery pack. It monitors each cell voltage, pack current, temperature and smoke/flame, estimates State of Charge (coulomb counting + voltage correction), and automatically disconnects the charger and load. If fire is detected, it cuts all power, latches the fault, sounds the alarm and switches on a suppression pump/exhaust fan.

## Features
- Per-cell voltage monitoring (over-voltage, under-voltage, imbalance)
- Current sensing with over-current cutoff
- State of Charge and charging/discharging status on 16x2 LCD
- Temperature warning (45 C), cutoff (55 C), fire (70 C)
- Smoke (MQ-2) and flame sensor fire detection, latched until power reset
- Separate charger, load and fire-suppression relays
- Serial CSV output: `packV,current,SoC,temp,smoke,status`

## Hardware
Arduino Nano, 4x 18650 cells + 4S BMS-style wiring, ACS712-20A, DS18B20, MQ-2, flame sensor, 3-channel relay module, 16x2 I2C LCD, buzzer, 2 LEDs, 10k resistors for dividers, buck converter to 5 V.

## Folder
- `code/EV_BMS_Fire_Protection.ino` - full firmware
- `docs/circuit_diagram.png` - connection diagram
- `media/EV_BMS_Demo.mp4` - simulation demo video

## Setup
1. Install `LiquidCrystal_I2C`, `OneWire` and `DallasTemperature` libraries.
2. Wire as per the diagram, calibrate `DIV_RATIO` with a multimeter, and tune `SMOKE_LIMIT` in clean air.
3. Upload the sketch and open Serial Monitor at 9600 baud.

## Safety
Li-ion packs can catch fire. Test with a current-limited supply first and keep a fire-safe setup.
