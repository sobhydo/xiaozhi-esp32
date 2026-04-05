# Movecall Moji2 ESP32-C5 Hardware Test Firmware

Standalone hardware test for all components on the Moji2 board.

## What it tests

| # | Test | Component | Pass Criteria |
|---|------|-----------|---------------|
| 1 | I2C Scan | ES8311 (U1) | Found at address 0x18 |
| 2 | ES8311 Init | ES8311 (U1) | Registers read/write OK |
| 3 | Speaker Tone | ES8311 DAC + Amp (U2) + Speaker | 1kHz tone audible |
| 4 | Mic Loopback | ES8311 ADC + Mic (MIC1) | Recorded audio plays back |
| 5 | LED Colors | RGB LED (LED2) | Red, Green, Blue cycle |
| 6 | Backlight | Display backlight (GPIO 2) | Brightness ramps up/down |
| 7 | Button | BOOT button (GPIO 28) | Press detected |
| 8 | Battery ADC | Battery voltage (ADC1_CH3) | Voltage reading displayed |
| 9 | PA Enable | Amplifier CTRL (GPIO 5) | Pin toggles HIGH/LOW |
| 10 | Display | ST77916 LCD | Color fill test |

## How to use

```bash
cd test_hardware
# Copy to main app and build, or build as standalone
idf.py set-target esp32c5
idf.py build flash monitor
```

## Controls
- **BOOT button short press**: Advance to next test
- **BOOT button long press**: Repeat current test
- Tests auto-advance after completion


```bash
cd ..
idf.py set-target esp32c5
idf.py menuconfig  # select Moji2 board
idf.py build flash monitor
```