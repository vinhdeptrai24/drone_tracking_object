# Cấu hình Flight Controller — F405 V3 (OmnibusF4Pro)

Lưu trữ firmware và tham số của flight controller dùng trong đồ án nhóm 46.

---

## Thông tin phần cứng (Flight Controller)

| Thông tin | Chi tiết |
|---|---|
| Board | F405 V3 (nhãn trên board) — flash target `omnibusf4pro` |
| Firmware | **ArduCopter 4.7.3** (stable), git `d9c5097c` |
| Flash | 960 KB |
| ESC | BLS 4-in-1 60A — giao thức DShot150 (`MOT_PWM_TYPE=5`) |
| Receiver | FlySky FS-A8S — iBUS trên pad `S` (SERIAL3) |
| GPS | M8N — UART1 (SERIAL1) |
| Compass | QMC5883P tích hợp trên board |
| Companion | Raspberry Pi 4 — kết nối qua USB (`/dev/ttyACM0`, MAVLink 2) |

---

## Danh sách toàn bộ thiết bị

| # | Thành phần | Model / Mô tả | SL |
|---|---|---|---|
| 1 | **Khung drone** | F450 Quadcopter Kit kèm mạch phân phối điện (PDB) | 1 |
| 2 | **Càng đáp** | Bộ càng đáp F450/F550 (carbon) | 1 bộ |
| 3 | **Bảo vệ cánh quạt** | Lưới bảo vệ propeller cho F450/F550 | 4 cái |
| 4 | **Động cơ** | XXD A2212 1400KV Brushless Motor (đầy đủ phụ kiện) | 4 |
| 5 | **Cánh quạt** | 1045 (10×4.5"), CW + CCW, màu đen | 2 cặp |
| 6 | **Flight Controller** | F405 V3 Flytower Stack (tích hợp BLS 4-in-1 ESC) | 1 |
| 7 | **ESC** | BLS 4-in-1 60A 2–6S (tích hợp vào stack F405 V3) | 1 |
| 8 | **GPS** | M8N 8M với giá đỡ (tương thích APm / PX4 / Pixhawk) | 1 |
| 9 | **Tay cầm RC** | FlySky i6 (2.4G, 6 kênh) + RX IA6B | 1 bộ |
| 10 | **Receiver thực dùng** | FlySky FS-A8S (2.4G, 8CH, PPM/iBUS/SBUS) | 1 |
| 11 | **Companion computer** | Raspberry Pi 4 Model B 4GB RAM (UK import) | 1 |
| 12 | **Vỏ tản nhiệt Pi** | Vỏ nhôm tản nhiệt kèm quạt cho Raspberry Pi 4 | 1 |
| 13 | **Nguồn Pi (bench)** | Sạc AC 100–240V → 5V 3A Type-C cho Raspberry Pi 4 (dùng khi setup trên bàn) | 1 |
| 14 | **Thẻ nhớ** | SanDisk Ultra 32GB MicroSDHC Class 10, upto 100MB/s | 1 |
| 15 | **Camera** | Webcam Logitech C270 720p HD (góc 55°, mic giảm ồn) | 1 |
| 16 | **Cáp hiển thị** | Cáp Micro HDMI → HDMI Full HD 1920×1080 (để setup Pi) | 1 |
| 17 | **Pin bay** | LiPo 3S 2200mAh 45C, giắc XT60 (Shangyi) | 1 |
| 18 | **Sạc pin** | B3 Pro AC Balance Charger dành cho LiPo 2S–3S | 1 |
| 19 | **Dây điện** | Dây silicon chịu nhiệt AWG 16 (1m) + AWG 18 (4m) | - |
| 20 | **Thiếc hàn** | Qida SnCu 0.8mm không chì, 5m | 1 |
| 21 | **Mỏ hàn** | LANLONG 30W dạng bút, kèm mũi dao 936 900M-T-K | 1 |
| 22 | **Gen co nhiệt** | Ống co nhiệt 5mm, dài 1m | 1 |

> **Ghi chú nguồn Pi:** Khi bay, Raspberry Pi 4 lấy 5V 3A từ BEC tích hợp trên stack F405 V3 (đã hàn và kiểm tra — ổn định). Sạc Type-C AC chỉ dùng khi setup trên bàn.
>
> **Ghi chú receiver:** FlySky FS-A8S được dùng thay cho IA6B đi kèm tay cầm vì nhỏ gọn hơn và hỗ trợ iBUS trực tiếp trên 1 dây.

---

## Các file trong thư mục

| File | Nội dung |
|---|---|
| `arducopter-4.7.3-omnibusf4pro.apj` | Firmware đã flash |
| `params-before-flash-4.7.3.param` | Tham số trước khi flash (1081 params) |
| `params-after-flash-4.7.3.param` | Tham số ngay sau flash |
| `params-final-4.7.3.param` | **Tham số cuối — đã calibrate và cấu hình đầy đủ** |
| `old-custom-firmware-4.7.2-flashdump.bin` | Dump firmware cũ 4.7.2 (trước khi nâng lên 4.7.3) |

---

## Khôi phục tham số

Dùng MAVProxy hoặc Mission Planner:

```bash
# MAVProxy
param load params-final-4.7.3.param

# Mission Planner: Full Parameter List → Load from file → params-final-4.7.3.param
```

---

## Sơ đồ kết nối

```
FlySky FS-A8S (iBUS)  →  pad S  →  SERIAL3 (USART6 RX)
GPS M8N               →  TX1/RX1 →  SERIAL1
Raspberry Pi 4        →  USB     →  /dev/ttyACM0 (MAVLink 2)
BLS ESC 4-in-1        →  S1–S4   →  DShot150
```

> **Lưu ý quan trọng:** pad `S` trên board này nối trực tiếp với USART6 RX (R6).
> Vì vậy SERIAL3 phải dùng cho RC receiver, không thể dùng R6/T6 cho companion computer.
> Raspberry Pi **bắt buộc** phải kết nối qua USB.

---

## Remap output ESC

Các pad output trên board được đấu dây theo thứ tự chiều kim đồng hồ,
không theo thứ tự chuẩn quad-X của ArduPilot. Đã sửa qua `SERVOn_FUNCTION`:

| Pad | Vị trí động cơ | SERVO_FUNCTION | Motor ArduPilot |
|---|---|---|---|
| S1 | Trước-trái | 35 (Motor3) | M3 |
| S2 | Trước-phải | 33 (Motor1) | M1 |
| S3 | Sau-phải | 36 (Motor4) | M4 |
| S4 | Sau-trái | 34 (Motor2) | M2 |

Kết quả: **M1=TR(CCW), M2=SL(CCW), M3=TL(CW), M4=SR(CW)** — đã xác minh bằng motor test không cánh.

---

## Chế độ bay — tay cầm FlySky i6

Tay cầm có công tắc 3 vị trí trên CH6 (`FLTMODE_CH=6`):

| Vị trí công tắc | FLTMODE | Chế độ | Mô tả |
|---|---|---|---|
| Dưới (1000 µs) | FLTMODE1 | **Stabilize** | Điều khiển thủ công hoàn toàn |
| Giữa (1500 µs) | FLTMODE3 | **Loiter** | Giữ vị trí GPS |
| Trên (2000 µs) | FLTMODE6 | **GUIDED** | Nhận lệnh từ Raspberry Pi |

> Gạt về **GUIDED** → drone nhận lệnh yaw/forward từ hệ thống tracking trên Pi.
> Gạt về **Stabilize** hoặc **Loiter** → giành lại quyền điều khiển ngay lập tức.

---

## Tình trạng calibration

| Hạng mục | Trạng thái |
|---|---|
| Accelerometer | Đã calibrate (`INS_ACCSCAL` ≈ 0.999/1.000/0.992) |
| Compass | Đã calibrate (offsets: -71.5, 29.5, -75.4) |
| RC (iBUS) | Đã calibrate: 1000 / 1500 / 2000 µs |
| Pin | 3S, monitor điện áp + dòng; cảnh báo thấp 10.5V |
| Pre-arm checks | Đã pass |

---

## Cài đặt pin (BATT_*)

| Tham số | Giá trị | Ý nghĩa |
|---|---|---|
| `BATT_MONITOR` | 4 | Đo cả điện áp + dòng |
| `BATT_VOLT_MULT` | 11.0 | Hệ số chia điện áp |
| `BATT_AMP_PERVLT` | 18.2 | Hệ số đo dòng |
| `MOT_BAT_VOLT_MIN` | 9.9 V | Điện áp tối thiểu (3S empty) |
| `MOT_BAT_VOLT_MAX` | 12.6 V | Điện áp đầy (3S full) |
| `BATT_LOW_VOLT` | 10.5 V | Ngưỡng cảnh báo thấp |

---

## Rollback về firmware cũ 4.7.2

Nếu cần quay về firmware custom 4.7.2 (`fb773567`):

```bash
python3 Tools/scripts/uploader.py --port /dev/ttyACM0 \
    old-custom-4.7.2-trimmed.apj
```

> `old-custom-4.7.2-trimmed.apj` = dump gốc đã cắt bỏ 16 KB cuối (vùng lưu param).
> Uploader từ chối ghi đè vùng param, nên phải dùng bản đã trim.

Để quay lại 4.7.3: flash `arducopter-4.7.3-omnibusf4pro.apj`.

---

## Lưu ý khi bay

- **SD card:** cắm thẻ FAT32 trước khi bay để lưu dataflash log.
- **Compass:** dùng onboard QMC5883P — kiểm tra nhiễu từ động cơ/ESC khi lắp ráp.
- **Loiter / RTL / GUIDED:** cần GPS fix 3D — bay ngoài trời, chờ lock GPS trước khi arm.
- **Lần đầu bay GUIDED:** test ở độ cao thấp (~2m), có người sẵn sàng lấy lại quyền điều khiển bằng cách gạt switch về Stabilize.
