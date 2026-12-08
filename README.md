# Spectrum monitor (CADSE board)

![Spectrum monitor running on the CADSE Dev Board, showing the 2.4 GHz Wi-Fi band](docs/cadse-spectrum.jpg)

Shows the spectrum from 1850 to 2650 MHz in six selectable ranges on the 128×64 SSD1306. The ESP32-S3's own Wi-Fi receiver acts as the SDR front end, so no extra RF hardware is needed.

The I/Q capture and tuning code was ported from [ESP-SDR](https://github.com/ESPARGOS/esp-sdr) (an ESP-IDF project) to the Arduino framework with the help of [Claude](https://claude.ai).

## Hardware

This firmware runs on the **CADSE board**. The hardware design files live in the CADSE hardware project:

**https://git.tu-berlin.de/mse/se/cadse-hardware**

The schematics of the core and head board are in that repository.

| Part | Pin |
|:--|:--|
| SSD1306 SDA | GPIO8 |
| SSD1306 SCL | GPIO9 |
| Touch Up / Down / X | GPIO1 / GPIO5 / GPIO4 |
| Bumper Left (to +3V3 when pressed) | GPIO16 |
| Bumper Right (to GND when pressed) | GPIO15 |

## Build

Open the folder in PlatformIO and run Upload, or use `pio run -t upload && pio device monitor`.
The serial log prints the memory layout check, the frame rate and the AGC gain.

## Display

```
2437.3 +38dB G55        <- peak frequency, level above noise floor, AGC gain index
 ▁▂█▇▂▁   ▁▁   ▂▅█▂     <- spectrum bars, dots = peak hold
──┴──┴──┴──┴──┴──┴──    <- ticks every 10 MHz
2410    2440    2470
```

- **Left / Right bumper**: previous / next frequency range (the header shows the range name for 1.5 s)
- **X**: peak hold on/off
- **Up / Down**: plot span 40 / 60 / 80 dB
- **Touch Left / Right**: receiver gain AUTO → 0 → 10 → … → 80 (forced again after every retune)
- Gain label: `G40m` = manual index 40, `G62a` = AGC chose 62. `*` = the gain changed inside one capture. The serial log shows the gain indices found in the samples. With a manual gain they must equal the setting, otherwise the gain did not latch.

## Ranges

| # | Range | Resolution | Status |
|:--|:--|:--|:--|
| 0 | 2402–2482 MHz (Wi-Fi, BLE) | 0.625 MHz/column | verified with generator |
| 1 | 2320–2400 MHz | 0.625 MHz/column | experimental |
| 2 | 2480–2560 MHz | 0.625 MHz/column | experimental |
| 3 | 2560–2640 MHz | 0.625 MHz/column | experimental |
| 4 | 2210–2650 MHz overview | 3.4 MHz/column | experimental |
| 5 | 1850–2210 MHz (6/5 divider) | 2.8 MHz/column | experimental |

Ranges outside the Wi-Fi band use ESP-SDR's private PLL tuning (`set_rf_freq_offset()` from Espressif's PHY library). The compiled code of that function and of the PLL routine it calls is byte-identical in the PHY libraries of ESP-IDF 4.4.7 (Arduino 2.x), 5.5.6 (Arduino 3.x) and ESP-SDR's pinned version. The board's antenna and front end are built for 2.4–2.5 GHz, so sensitivity drops outside that band. Check each experimental range with a signal generator: frequency, mirror direction and whether the PLL locks at all.

## How it works

1. `IqCapture` starts Wi-Fi in receive-only promiscuous mode (`WIFI_MODE_NULL`, nothing is transmitted).
2. For each 20 MHz segment of the range (e.g. 2412, 2432, 2452, 2472 MHz), the receiver is tuned and the undocumented dump engine copies 8192 raw I/Q samples at 40 MS/s into the reserved SRAM window `0x3fcd0000`.
3. `main.cpp` removes the DC offset and averages 32 Hann-windowed 256-point FFTs (Bartlett/Welch averaging without overlap). It keeps the inner ±10 MHz of each channel, so four channels cover 80 MHz.
4. 512 bins are reduced to 128 columns (max of 4 bins, 0.625 MHz per pixel) and drawn by `SpectrumDisplay`.

The register sequence is taken from [ESP-SDR](https://github.com/ESPARGOS/esp-sdr) (commit 3ab3b65, `main/targets/esp32s3/receiver.c` and `docs/how-it-works.md`), snapshot mode only. Every borrowed line is marked in the code with its source and line numbers. Tuning follows ESP-SDR's `s3_tune()` and `rx_lo.h`. The private calibration routines of ESP-SDR (DC and gain table rebuild) are not used, because their offsets depend on the exact PHY library version.

## Limitations

- Levels are relative (dB, uncalibrated). Gain indices are not dB steps.
- Each capture is only about 205 µs. Short bursts (BLE, nRF24) are caught by chance and show up mainly in the peak hold.
- Each channel center has a DC/LO spur. The three center bins are interpolated.
- No per-frequency receiver recalibration (ESP-SDR rebuilds DC and gain tables when retuning). DC is removed in software instead.
- The dump engine is undocumented and could behave differently on other chip revisions.

## Troubleshooting

- **"OVERLAPS DUMP WINDOW" in the log**: static RAM or IRAM has grown into `0x3fcd0000`. Reduce static buffers.
- **Capture failures in the log**: the dump engine didn't finish. Reset the board.
- **Frequency mapping**: `SPECTRUM_INVERTED = true` is set because the S3 delivers a mirrored spectrum (measured with a CW generator). The serial log prints the raw peak offset per LO for checks.

## License

This project is licensed under the GNU General Public License v3.0, see [`LICENSE`](LICENSE). The capture sequence is derived from [ESP-SDR](https://github.com/ESPARGOS/esp-sdr) (GPL-3.0), so derived works must also be shared under GPL-3.0.
