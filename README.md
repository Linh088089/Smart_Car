# Smart Car — Hệ thống điều khiển xe tự hành đa nền tảng (V6.4.3)

Smart Car là hệ thống điều khiển xe nhúng thực tế kết hợp **STM32F446RE**, **ESP32**, **Web Dashboard** và **ứng dụng Android nhận diện giọng nói tiếng Việt offline (Sherpa-ONNX)**. Hệ thống hỗ trợ điều khiển thủ công PWM, lái servo độc lập, điều khiển vận tốc vòng kín PI theo encoder, chạy theo quãng đường chính xác (Group D) và đồng bộ hai chiều giữa tốc độ PWM (%) và vận tốc mục tiêu (m/s).

---

## 1. Kiến trúc hệ thống

```text
[Android App (Sherpa-ONNX Offline VI ASR + WebView + Native WS)]
                         │  Wi-Fi AP + WebSocket (JSON)
                         ▼
[ESP32 Gateway (AsyncWebServer + Command Parser + CAN Gateway)]
                         │  CAN Bus 500 kbps (Standard 11-bit)
                         ▼
[STM32F446RE (Vehicle FSM + Safety + PI Speed + Distance Controller)]
                         │  PWM (TIM1) / Quadrature Encoder (TIM2) / Servo
                         ▼
[Động cơ DC JGB37-520 + Encoder 1320 CPR + Cơ cấu lái Servo]
```

### Vai trò từng thành phần
- **`SMART_CAR_STM32/`**: Bộ điều khiển thời gian thực (STM32F446RE, HAL/CMSIS). Đảm nhiệm máy trạng thái xe (`DISARMED`, `READY`, `MANUAL_FORWARD/REVERSE/STOP`, `FAULT`, `ESTOP`), đọc encoder cầu phương x4 (1320 CPR, `0.1237597 mm/tick`), điều khiển PWM, vòng kín PI vận tốc kèm bảng feedforward thực nghiệm theo từng chiều, bộ điều khiển quãng đường (Group D) và cơ chế an toàn (IWDG, watchdog CAN/lease 150 ms, bảo vệ kẹt/ngược chiều, tự phục hồi CAN khi khởi động).
- **`SMART_CAR_ESP32/`**: Cổng giao tiếp Wi-Fi AP + WebSocket + CAN TWAI (PlatformIO / Arduino-ESP32). Phục vụ bản nén gzip production của Web Dashboard (`dashboard_asset.h`), phân quyền điều khiển duy nhất (`CLAIM_CONTROL`), kiểm duyệt lệnh, duy trì lease quãng đường (`0x103` DLC=8) và phát telemetry 20 Hz.
- **`Web_controller/`**: Giao diện Web Dashboard SPA (ES Modules), bộ phân tích lệnh giọng nói tiếng Việt (`voice-command-parser.js`), bộ điều phối lệnh (`voice-command-controller.js`), bảng quy đổi thực nghiệm hai chiều PWM ↔ m/s (`speed-lut.js`) và cầu nối WebSocket (`websocket-adapter.js`).
- **`SMART_CAR_ANDROID/`**: Ứng dụng Android (Kotlin) bọc WebView Dashboard, quản lý WebSocket native ổn định và chạy nhận diện giọng nói tiếng Việt hoàn toàn offline bằng Sherpa-ONNX kèm VAD + `TranscriptGuard` + `hotwords.txt`.
- **`shared/`**: Định nghĩa giao thức và giới hạn vận tốc dùng chung giữa STM32 và ESP32 (`velocity_envelope.h`).

---

## 2. Giao tiếp CAN & WebSocket

- **CAN Bus (STM32 ↔ ESP32)**:
  - `0x050`: Dừng khẩn cấp (E-STOP).
  - `0x100`: Lệnh chạy PWM / PI vận tốc và góc lái (`DLC=6/8`).
  - `0x102`: Lệnh chạy theo quãng đường (PWM hoặc PI vận tốc).
  - `0x103`: Lease duy trì tác vụ quãng đường, cập nhật góc lái và cập nhật tốc độ trực tiếp (`DLC=4/8`, có `speed_req_id`).
  - `0x104`: Hủy tác vụ quãng đường.
  - `0x105`: Lệnh hệ thống (`ARM`, `DISARM`, `CLEAR_FAULT`, điều khiển servo).
  - `0x110`: Heartbeat từ ESP32.
  - `0x200` / `0x201` / `0x202`: Telemetry vận tốc, odometry/encoder, trạng thái hệ thống & lỗi.
  - `0x203` / `0x204`: Trạng thái tác vụ quãng đường và phản hồi xác nhận tốc độ (`BASELINE` / `ACCEPTED` / `REJECTED`) có thẩm quyền từ STM32.
- **WebSocket (ESP32 ↔ Dashboard / Android)**: Gửi/nhận gói JSON cho điều khiển, quyền sở hữu phiên, giữ kết nối (`PING/PONG`) và telemetry thời gian thực.

---

## 3. Tính năng điều khiển chính (V6.4.3)

- **Group A — Điều khiển PWM thủ công & giọng nói**: Dải PWM `10–100%`, không giới hạn vận tốc ở chế độ Manual PWM.
- **Group B — Điều khiển lái độc lập**: Góc lái `-35°..+35°`, cập nhật được cả khi đứng yên lẫn khi đang chạy liên tục hoặc chạy theo quãng đường.
- **Group C — Điều khiển vận tốc vòng kín PI hai chiều**: Dải `0.07–0.90 m/s` (bước `0.01 m/s`, trần PWM PI `95%`), bảng feedforward thực nghiệm riêng cho chiều tiến và chiều lùi.
- **Group D — Di chuyển theo quãng đường bằng encoder**: Dải `0.10–5.00 m` (bước `0.01 m`), hỗ trợ cả chế độ PWM lẫn PI vận tốc, tự động dừng đúng điểm và đặt lại quãng đường phiên về `0.00 m` sau khi xác nhận đứng yên; hỗ trợ tăng/giảm và chuyển đổi chế độ PWM ↔ PI trực tiếp trong khi đang chạy có xác nhận STM32 (`0x204`).
- **Đồng bộ hai chiều PWM & Vận tốc (V6.4.3)**:
  - Hai thanh trượt đồng bộ trên Dashboard: **`GIỚI HẠN TỐC ĐỘ (PWM)`** (`10–100%`) và **`Giới hạn tốc độ (m/s)`** (`0.07–0.90 m/s`), quy đổi theo bảng đo thực nghiệm 60 phiên, xử lý đúng vùng chết chiều lùi `10–20%` và cảnh báo bão hòa trần PI `95%`.
  - Hỗ trợ lệnh giọng nói đặt trực tiếp `%` (`"Tốc độ 40 phần trăm"`, `"Tăng tốc lên 70 phần trăm"`, `"Giảm tốc xuống 30 phần trăm"`) và `m/s` (`"Tốc độ 0,5 mét trên giây"`, `"Tăng tốc lên 0,6 mét trên giây"`, `"Giảm tốc xuống 0,2 mét trên giây"`). Cấu hình khi đứng yên không làm quay động cơ và áp dụng cho các lệnh `"Tiến lên"` / `"Tiến lên 2 mét"` kế tiếp.
- **An toàn**: Bắt buộc `ARM` chủ động, không tự re-arm, watchdog lease `150 ms`, giới hạn thời gian tác vụ quãng đường `120 s`, `STOP` giữ `ARM` khi an toàn, `ESTOP`/`DISARM` ngắt động cơ ngay lập tức.

---

## 4. Cấu trúc thư mục

```text
Smart_Car/
├── SMART_CAR_ANDROID/    # Ứng dụng Android (Kotlin, Sherpa-ONNX offline ASR, Native WS)
├── SMART_CAR_ESP32/      # Firmware ESP32 (PlatformIO, WebSocket, CAN Gateway, Dashboard asset)
├── SMART_CAR_STM32/      # Firmware STM32F446RE (HAL/CMSIS, CAN, PI Speed, Distance, Safety)
├── Web_controller/       # Mã nguồn Web Dashboard + script đóng gói production cho ESP32
├── shared/               # Header dùng chung giữa STM32 và ESP32 (velocity_envelope.h)
├── .gitignore
└── README.md
```

---

## 5. Hướng dẫn build & phụ thuộc

### 5.1. Web Dashboard (tạo asset cho ESP32)
Yêu cầu: Node.js 18+.
```bash
cd Web_controller
npm ci
node tests/bundle-for-esp32.js
```
Lệnh trên tạo `Web_controller/dist/index.html.gz` và cập nhật `SMART_CAR_ESP32/src/websocket/dashboard_asset.h`.

### 5.2. Firmware ESP32
Yêu cầu: PlatformIO Core (`pio`) và cấu hình SoftAP cục bộ. Trong `SMART_CAR_ESP32`, sao chép `src/wifi/wifi_ap.example.h` thành `src/wifi/wifi_ap.local.h`, giới hạn quyền đọc và đặt `SMART_CAR_AP_PASSWORD` bằng mật khẩu riêng từ 8 đến 63 byte. Git bỏ qua file cục bộ; không commit hoặc chia sẻ file này. Build từ chối cấu hình thiếu hoặc để trống. Việc chuẩn bị source không thay mật khẩu trên thiết bị đã triển khai.

```bash
cd SMART_CAR_ESP32
pio run
```
Ảnh firmware xuất ra tại `SMART_CAR_ESP32/.pio/build/esp32doit-devkit-v1/firmware.bin`.

### 5.3. Firmware STM32F446RE
Yêu cầu: `arm-none-eabi-gcc`, `make`.
```bash
cd SMART_CAR_STM32
make -j4
```
Ảnh firmware xuất ra tại `SMART_CAR_STM32/build/SMART_CAR_STM32.bin`.

### 5.4. Ứng dụng Android (Offline Vietnamese ASR)
Yêu cầu: JDK 17, Android SDK (compileSdk 35, minSdk 26).

AAR, mô hình, tokenizer và hotword list không được phân phối trong Git. Xem [nguồn tải, SHA-256 và giấy phép riêng của từng thành phần](SMART_CAR_ANDROID/THIRD_PARTY_NOTICES.md). Sau khi đọc điều khoản upstream, tải hai artifact đúng phiên bản vào một thư mục riêng. Chuẩn bị `hotwords.txt` UTF-8 do bạn có quyền sử dụng (mỗi dòng một cụm từ theo [định dạng Sherpa-ONNX](https://k2-fsa.github.io/sherpa/onnx/hotwords/index.html)); dùng danh sách nội bộ đã nghiệm thu nếu cần giữ nguyên voice bias của bản đã triển khai. Từ repository root:

```bash
cd SMART_CAR_ANDROID
python3 -I prepare_asr.py \
  --model /path/to/sherpa-onnx-zipformer-vi-30M-int8-2026-02-09.tar.bz2 \
  --aar /path/to/sherpa-onnx-2.0.3.aar \
  --hotwords /path/to/hotwords.txt
./gradlew assembleDebug
```

Script đối chiếu SHA-256 trước khi đọc model archive, chỉ lấy file dùng lúc chạy và tái tạo `bpe.vocab` từ `bpe.model`. Nó không ghi đè tài nguyên cục bộ khác nội dung. APK mới là kết quả build riêng; không phải artifact có SHA-256 trong mục 6.

---

## 6. Tổ hợp firmware V6.4.3 đã nghiệm thu phần cứng

Xem [ghi chú phát hành `v6.4.3-stable`](RELEASE_NOTES.md) để đối chiếu SHA-256 đầy đủ.

| Thành phần | Phiên bản | Kích thước | SHA-256 (8 ký tự đầu) |
|---|---|---|---|
| **STM32** | V6.4.2.1 | `54,600 B` | `645d5ab5` |
| **ESP32** | V6.4.3 | `1,270,816 B` | `9f083177` |
| **Android APK** | V6.3 | `239,778,771 B` | `38660665` |
| **Dashboard gzip** | V6.4.3 | `57,752 B` | — |
