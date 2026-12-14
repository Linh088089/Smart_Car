# Smart Car — Automotive Embedded Systems & Autonomous Driving AI

*An intelligent vehicle control platform integrating embedded ECUs, CAN communication, closed-loop motion control and offline AI voice recognition, designed as a foundation for future ADAS and autonomous driving applications.*

## Project Overview

Smart Car is a scaled vehicle platform for developing and validating automotive embedded control, distributed ECU communication, real-time motion control, and AI-based human–machine interaction. It brings together vehicle control engineering, in-vehicle communication, and Automotive AI on a physical prototype.

**V6.4.3 implements vehicle control and voice interaction, not autonomous driving.** A human operator commands the vehicle; the ECUs handle motion control and safety interlocks. Perception-based advanced driver-assistance systems (ADAS) and autonomous driving are long-term development objectives, not deployed capabilities.

## System Architecture

```mermaid
flowchart TD
    Android["Android HMI · WebView and offline Vietnamese ASR"]
    Dashboard["Web Dashboard · operation, configuration, and telemetry"]
    Gateway["ESP32 · Communication Gateway ECU and embedded web server"]
    CAN["CAN Bus · 500 kbit/s"]
    Vehicle["STM32F446RE · Vehicle Control ECU"]
    Motor["DC Motor · longitudinal actuation"]
    Encoder["Quadrature Encoder · velocity and distance feedback"]
    Servo["Steering Servo · steering actuation"]

    Android -->|Hosts in WebView| Dashboard
    Android <-->|Native WebSocket| Gateway
    Dashboard <-->|WebSocket in browser mode| Gateway
    Gateway -->|Serves dashboard assets| Dashboard
    Gateway <--> CAN
    CAN <--> Vehicle
    Vehicle -->|PWM drive command| Motor
    Motor -->|Rotation| Encoder
    Encoder -->|Quadrature feedback| Vehicle
    Vehicle -->|Steering command| Servo
```

The ESP32 serves the Dashboard, validates incoming commands, manages controller ownership, and bridges WebSocket traffic to CAN. The STM32F446RE owns the motion state machine and runs the longitudinal controller locally. It measures quadrature encoder feedback, drives the DC motor, commands the steering servo, and reports control state and telemetry. The Android HMI hosts the Dashboard in WebView and uses a native WebSocket connection to the gateway; the Dashboard also runs directly in a browser.

The diagram shows only implemented components. Future perception and planning modules are listed separately in the [development roadmap](#autonomous-driving-development-roadmap).

## Core Features — Implemented

| Area | V6.4.3 capability |
|---|---|
| Distributed control | STM32 Vehicle Control ECU and ESP32 Gateway ECU communicating over CAN. |
| Longitudinal motion | Bidirectional manual PWM, closed-loop PI velocity control, and encoder-based velocity and distance measurement. |
| Steering | Independent steering angle commands through a servo. |
| Distance missions | Encoder-based movement to a commanded distance, with speed adjustments and PWM/PI mode transitions during an active mission. |
| Speed configuration | Synchronized PWM duty and target velocity controls in the Dashboard. |
| Operator interfaces | Android HMI, embedded Web Dashboard, and offline Vietnamese voice commands using Sherpa-ONNX. |
| Communication and telemetry | WebSocket commands and real-time telemetry between the HMI and gateway; CAN commands, status, and acknowledgments between ECUs. |
| Motion safeguards | Explicit `ARM` and `DISARM`, emergency stop, communication watchdogs, and fail-safe motion inhibition on timeout or relevant faults. |

## Automotive Control Engineering

- **Longitudinal control and steering.** The STM32 converts operator requests into bidirectional motor drive and a separate steering servo command. The encoder supplies longitudinal feedback; no closed-loop steering angle feedback is claimed.
- **Feedforward plus PI.** Direction-specific feedforward lookup tables (LUTs) estimate the required PWM duty; the PI loop corrects velocity error using encoder feedback. Manual PWM mode does not use the PI controller.
- **Empirical PWM-to-velocity mapping.** Separate forward and reverse characterization captures the drivetrain's asymmetric response. The Dashboard uses its [speed LUT](Web_controller/src/services/speed-lut.js) to synchronize PWM and velocity settings. These settings are not equivalent closed-loop guarantees.
- **Dynamic distance missions.** The STM32 tracks encoder-derived distance while the gateway maintains the command lease. An operator can request a speed change or switch between PWM and PI control without restarting the mission. CAN lease/update frames (`0x103`) carry speed updates; the STM32 reports whether the update was accepted or rejected (`0x204`).
- **Safety state management.** The ECU enforces state transitions, command freshness, and motion inhibition. These are prototype safeguards, not automotive functional-safety certification or evidence of ISO 26262 compliance.

## Artificial Intelligence

The implemented AI capability is **offline Vietnamese automatic speech recognition**. The Android app uses Sherpa-ONNX to recognize speech on-device, applies transcript filtering, and maps supported natural-language phrases to vehicle commands such as movement, stopping, and speed or distance settings. Voice is an operator interface, not a substitute for the ECU's state checks and motion safeguards.

This release does not interpret camera input, detect lanes or objects, localize the vehicle, or plan trajectories. Speech recognition and future autonomous-driving perception are separate capabilities.

## Autonomous Driving Development Roadmap

The following items are **planned research and development**, not V6.4.3 features:

1. Camera-based environmental perception.
2. Lane detection and lane following.
3. Vehicle and obstacle detection.
4. Traffic sign recognition.
5. Adaptive Cruise Control (ACC).
6. Automated Emergency Braking (AEB).
7. IMU integration and sensor fusion.
8. Vehicle localization.
9. Behavior planning.
10. Trajectory planning and tracking.
11. An integrated autonomous driving architecture.

The STM32 and ESP32 platform provides low-level motion control and communication interfaces for a future high-level AI computing unit. That unit would handle perception, decision-making, and planning; the existing ECU layer would continue to enforce motion limits and state checks. No SAE automation level is assigned to the current prototype.

## Technology Stack

| Layer | Technologies |
|---|---|
| Vehicle Control ECU | Embedded C, STM32F446RE, STM32 HAL/CMSIS, GNU Arm toolchain and Make |
| Communication Gateway ECU | Embedded C++, ESP32, Arduino framework and PlatformIO |
| In-vehicle communication | CAN Bus between the STM32 and ESP32 ECUs |
| Android HMI | Android, Kotlin, WebView, Gradle, and Java 17 toolchain |
| Web Dashboard | JavaScript, HTML, CSS, and WebSocket |
| Offline speech recognition | Sherpa-ONNX with a Vietnamese model provisioned locally |
| Vehicle motion control | Quadrature encoder feedback, bidirectional PWM, feedforward LUTs, and PI velocity regulation |

## Experimental Validation

The PWM-to-velocity characterization used **60 measurement sessions** and **5,324 steady-state samples**, with separate forward and reverse measurements. The PWM operating range was **10–100%**. The **0.07–0.90 m/s** PI range is the configurable target range in the firmware, not a guarantee that every target can be reached or held under load.

The characterization was performed with the wheels elevated and unloaded. It supported tuning the [STM32 feedforward tables](SMART_CAR_STM32/src/speed/speed_controller.c) and the Dashboard mapping; it does not establish road-loaded performance, stopping distances, or autonomous-driving accuracy.

## Repository Structure

```text
Smart_Car/
├── SMART_CAR_STM32/     # Vehicle Control ECU, STM32 HAL/CMSIS, and Makefile
├── SMART_CAR_ESP32/     # Gateway ECU, embedded Dashboard asset, and PlatformIO
├── SMART_CAR_ANDROID/   # Android HMI and local ASR provisioning script
├── Web_controller/      # Dashboard source, production assets, and bundler
├── shared/              # Shared control definitions and velocity envelope
├── .gitignore
├── README.md
└── RELEASE_NOTES.md
```

## Build and Configuration

Run each command block from the repository root. New builds are not the hardware-accepted artifacts listed below.

### Web Dashboard

Requires Node.js 18 or later.

```bash
cd Web_controller
npm ci
node tests/bundle-for-esp32.js
```

This generates `Web_controller/dist/index.html.gz` and updates `SMART_CAR_ESP32/src/websocket/dashboard_asset.h`.

### ESP32 Gateway ECU

Requires PlatformIO Core (`pio`) and a private local SoftAP configuration. Copy the [template](SMART_CAR_ESP32/src/wifi/wifi_ap.example.h) to `SMART_CAR_ESP32/src/wifi/wifi_ap.local.h`, restrict access to the local file, and set `SMART_CAR_AP_PASSWORD` to a private password of 8–63 bytes. Git ignores the local file; never commit or share it. The build rejects a missing or empty configuration. This setup does not change credentials on a deployed vehicle.

```bash
cd SMART_CAR_ESP32
pio run
```

Output: `SMART_CAR_ESP32/.pio/build/esp32doit-devkit-v1/firmware.bin`.

### STM32 Vehicle Control ECU

Requires `arm-none-eabi-gcc` and Make. See the [STM32 third-party notices](SMART_CAR_STM32/THIRD_PARTY_NOTICES.md) for upstream provenance and license terms.

```bash
cd SMART_CAR_STM32
make -j4
```

Output: `SMART_CAR_STM32/build/SMART_CAR_STM32.bin`.

### Android HMI and Offline ASR

Requires JDK 17, Python 3 for provisioning, and Android SDK (`compileSdk` 35, `minSdk` 26).

1. Review the [Android third-party notices](SMART_CAR_ANDROID/THIRD_PARTY_NOTICES.md) for official download links, pinned SHA-256 digests, and applicable terms. Obtain the **Sherpa-ONNX v2.0.3 AAR** and the **Vietnamese 30M INT8 model archive dated 2026-02-09** from those upstream sources. The separately licensed model is not covered by the runtime's Apache-2.0 license; the upstream model card declares **CC BY-NC-ND 4.0**. Check the terms before acquiring, using, adapting, or distributing the model or an APK containing it.
2. Prepare a local UTF-8 `hotwords.txt` that you have the right to use, following the [Sherpa-ONNX hotword format](https://k2-fsa.github.io/sherpa/onnx/hotwords/index.html). The repository does not distribute the AAR, model, tokenizer files, or internal hotword list.
3. Provision the files and build:

   ```bash
   cd SMART_CAR_ANDROID
   python3 -I prepare_asr.py \
     --model /path/to/sherpa-onnx-zipformer-vi-30M-int8-2026-02-09.tar.bz2 \
     --aar /path/to/sherpa-onnx-2.0.3.aar \
     --hotwords /path/to/hotwords.txt
   ./gradlew assembleDebug
   ```

The provisioning script verifies the downloaded artifacts, extracts only required runtime inputs, and derives `bpe.vocab` locally. It does not overwrite existing inputs with different contents.

## Current Stable Release

The [**`v6.4.3-stable`**](https://github.com/Linh088089/Smart_Car/tree/v6.4.3-stable) source tag documents the following hardware-accepted combination. See [release notes](RELEASE_NOTES.md) for the original artifact sizes and full SHA-256 checksums.

| Component | Accepted version | SHA-256 prefix |
|---|---|---|
| STM32 firmware | V6.4.2.1 | `645d5ab5` |
| ESP32 firmware | V6.4.3 | `9f083177` |
| Android APK | V6.3 | `38660665` |
| Web Dashboard | V6.4.3 | — |

The public source snapshot contains publication-related configuration changes, including local Wi-Fi and ASR provisioning. Builds from this snapshot are **not necessarily bit-identical** to the original deployed firmware or APK.

## Project Vision

**Automotive Embedded Systems → Vehicle Control → ADAS → Autonomous Driving AI**

Smart Car aims to develop progressively into a scaled intelligent automotive platform that integrates perception, decision-making, and vehicle motion control. The current release provides the embedded control and communication foundation for that work.
