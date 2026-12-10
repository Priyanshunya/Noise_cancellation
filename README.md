# Active Noise Cancellation Node (ESP32-S3)

Standalone active noise cancellation hardware prototype and tethered USB-C bench console built around an ESP32-S3-N16R8, an INMP441 I2S MEMS microphone, and a MAX98357A Class-D amplifier driving a 3W speaker.

| Open Perfboard Layout | With Foam Acoustic Baffle |
| :---: | :---: |
| ![Open Perfboard Layout](docs/images/layout_open.jpg) | ![Foam Acoustic Baffle](docs/images/layout_baffle.jpg) |

## Hardware & Acoustic Isolation

Single-board acoustic cancellation setups easily break down from speaker-to-mic feedback and shared-rail noise. This prototype uses a long green perfboard (~8–10 in) to separate the acoustic and electrical paths:

* **Microphone Riser:** INMP441 I2S microphone mounted on a small vertical perfboard piece facing outward at one end of the board.
* **Core & USB Telemetry:** ESP32-S3-N16R8 mounted in the center, powered over USB-C with no battery on the bench rig.
* **Amplifier & Speaker:** MAX98357A I2S Class-D amplifier and a 3W speaker mounted toward the opposite end of the board.
* **Acoustic Baffle / Earcup:** A yellow foam stress ball cut and hollowed out over the speaker to damp rear/side acoustic bleed back toward the microphone and allow cushioned earcup testing.

## Pin Configuration (ESP32-S3-N16R8)

| Signal | ESP32-S3 GPIO | Peripheral / Notes |
| :--- | :---: | :--- |
| `MIC_BCLK` | `GPIO 4` | `I2S_NUM_0` RX bit clock (INMP441 `SCK`) |
| `MIC_WS` | `GPIO 5` | `I2S_NUM_0` RX word select (INMP441 `WS`) |
| `MIC_DIN` | `GPIO 6` | `I2S_NUM_0` RX data in (INMP441 `SD`; `L/R` tied to `GND`) |
| `AMP_SD` | `GPIO 11` | Amplifier shutdown/mute control (held `LOW` during I2S bring-up) |
| `AMP_BCLK` | `GPIO 12` | `I2S_NUM_1` TX bit clock (MAX98357A `BCLK`) |
| `AMP_LRC` | `GPIO 13` | `I2S_NUM_1` TX word select (MAX98357A `LRC`) |
| `AMP_DOUT` | `GPIO 14` | `I2S_NUM_1` TX data out (MAX98357A `DIN`) |

Avoids strapping pins (`GPIO 0, 3, 45, 46`), Octal PSRAM pins (`GPIO 35–37`), and native USB pins (`GPIO 19, 20`).

## Dual-Core Architecture & Acoustic Timing

* **Core 1 (Real-Time DSP):** Runs a 48 kHz, 16-sample frame I2S loop (`0.333 ms` frame period) with zero `Serial` calls or heap allocations. Applies a high-pass filter, a low-pass noise-band biquad filter, a sample ring buffer to align anti-phase timing across the physical mic-to-speaker spacing and electronic latency, phase inversion (`180°` or `0°`), gain scaling with `tanhf` limiting, and speech-band gain ducking (`>600 Hz` detector).
* **Core 0 (USB Telemetry & Control):** Streams decimated waveform snapshots (`3 kHz` snapshot rate) and level/timing metrics over USB-C serial while accepting live tuning commands (`ANC`, `PHASE`, `MUTE`, `VAD`, `DELAY`, `GAIN`, `HPF`, `LPF`, `VTHR`, `DUCK`, `RESET`).
