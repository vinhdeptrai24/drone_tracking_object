# Hệ thống theo dõi mục tiêu cho drone — Nhóm 46

Ứng dụng theo dõi một người được chọn từ camera, tính sai số vị trí so với tâm khung hình, và gửi lệnh điều khiển đến flight controller ArduPilot qua MAVLink.

Chạy được trên cả **laptop** (có cửa sổ hiển thị) và **Raspberry Pi** (không màn hình, headless).

---

## Các thuật toán sử dụng

| Thuật toán | Mục đích | File |
|---|---|---|
| **YOLOv8n** | Phát hiện người trong khung hình | `objecttracker.py` |
| **CSRT / KCF** | Theo dõi mục tiêu frame-by-frame | `objecttracker.py` |
| **Kalman Filter** | Làm mịn vị trí, dự đoán khi mục tiêu bị che khuất | `kalman_tracker.py` |
| **Hungarian Algorithm** | Ghép detection với track tối ưu | `identity_guard.py` |
| **HSV Histogram** | Nhận dạng màu sắc mục tiêu để tránh drift | `identity_guard.py` |
| **P-controller** | Tính lệnh yaw và forward từ sai số pixel | `guidance.py` |

---

## Cấu trúc project

```
run.py                  Chương trình chính — vòng lặp chính, HUD, bàn phím/chuột
tracker_app/
  camera.py             Nguồn video: webcam, file, RTSP, Pi camera
  objecttracker.py      CSRT/KCF/MIL + YOLOv8n (async background thread)
  kalman_tracker.py     Kalman Filter [cx, cy, vx, vy]
  identity_guard.py     Hungarian + HSV — chống tracker drift sang người khác
  guidance.py           Sai số pixel → lệnh yaw-rate / forward (P-controller)
  mavlink_out.py        Gửi lệnh đến FC qua MAVLink (mặc định dry-run)
  streamer.py           MJPEG HTTP server — xem live từ browser laptop
  recorder.py           Ghi log CSV + video mp4
tools/
  selftest.py           Kiểm tra cài đặt và logic không cần camera
  preflight.py          Kiểm tra READY trước khi bay
```

---

## Cài đặt

### Trên laptop (Windows)

```bash
cd object_tracking
python -m venv env
env\Scripts\pip install opencv-contrib-python numpy scipy pymavlink ultralytics
```

### Trên Raspberry Pi

Xem hướng dẫn chi tiết: **[PI_SETUP.md](PI_SETUP.md)**

---

## Cách chạy

### Chế độ browse + click để chọn mục tiêu (khuyến nghị)

```bash
# Windows laptop
.\env\Scripts\python.exe run.py --source 0 --detector yolo --identity-guard --tracker kcf

# Raspberry Pi (headless, stream về laptop)
python run.py --source /dev/video0 --detector yolo --identity-guard --tracker kcf --headless --stream-port 8080
```

**Cách dùng:**
1. Cửa sổ mở ra → YOLO tự động phát hiện và vẽ hộp xanh quanh tất cả người
2. Click chuột vào người muốn theo dõi → drone bắt đầu bám
3. Nhấn `r` để quay về browse và chọn lại

### Chạy với ghi log

```bash
.\env\Scripts\python.exe run.py --source 0 --detector yolo --identity-guard --tracker kcf --record runs\
```

### Chạy kết nối FC (trên Pi)

```bash
python run.py --source /dev/video0 --detector yolo --identity-guard --tracker kcf \
    --headless --stream-port 8080 --mavlink /dev/ttyACM0 --enable-control
```

---

## Phím tắt

| Phím / Thao tác | Chức năng |
|---|---|
| **Click chuột** vào người | Chọn mục tiêu để theo dõi |
| `r` | Reset về browse mode (YOLO scan lại) |
| `s` | Vẽ tay chọn vùng mục tiêu |
| `d` | Dùng YOLO lấy lại mục tiêu |
| `p` | Tạm dừng / tiếp tục |
| `q` hoặc ESC | Thoát |

---

## Theo dõi từ xa qua browser

Khi chạy với `--stream-port 8080`, mở browser trên laptop:

```
http://<PI_IP>:8080
```

Hiển thị live stream với HUD: trạng thái tracking, FPS, sai số vị trí, vận tốc Kalman.

---

## Điều khiển drone (cơ chế)

```
Target lệch PHẢI / TRÁI  →  drone xoay theo (yaw-rate)
Target quá NHỎ (xa)      →  drone tiến lại gần
Target quá LỚN (gần)     →  drone lùi ra xa
Độ cao                   →  ArduPilot giữ cố định trong GUIDED mode
```

Thông số điều chỉnh:

| Tham số | Mặc định | Ý nghĩa |
|---|---|---|
| `--desired-size` | 0.30 | Giữ khoảng cách sao cho người chiếm 30% chiều cao frame |
| `--yaw-gain` | 45 | Độ nhạy xoay (deg/s mỗi đơn vị sai số) |
| `--deadband` | 0.06 | Vùng chết — dưới 6% sai số không phản ứng |
| `--max-yaw-rate` | 30 | Tốc độ xoay tối đa (deg/s) |
| `--max-forward` | 0.6 | Tốc độ tiến/lùi tối đa (m/s) |

---

## Hiệu năng thực đo (laptop Windows)

| Cấu hình | FPS |
|---|---|
| CSRT, 640×480 | ~14 fps |
| **KCF, 640×480** | **~30 fps** (giới hạn camera) |
| YOLO async (background thread) | ~16 fps riêng lẻ |
| KCF + YOLO async | ~30 fps tổng |

→ **Dùng `--tracker kcf`** để đạt FPS tối đa. Identity Guard bù đắp cho độ chính xác thấp hơn của KCF.

---

## Kiểm tra cài đặt

```bash
.\env\Scripts\python.exe tools\selftest.py
```

Kết quả mong đợi: `RESULT: PASS`

---

## Phần cứng sử dụng

| Thành phần | Model |
|---|---|
| Khung drone | F450 Quadcopter (kèm PDB) |
| Động cơ | XXD A2212 1400KV Brushless ×4 |
| Cánh quạt | 1045 (10×4.5") CW+CCW |
| Flight Controller | F405 V3 Flytower Stack |
| ESC | BLS 4-in-1 60A (tích hợp trong FC stack) |
| GPS | M8N 8M (cho Loiter / RTL / GUIDED) |
| Tay cầm | FlySky i6 (2.4G, 6 kênh) |
| Receiver | FlySky FS-A8S (iBUS → FC) |
| Companion computer | **Raspberry Pi 4 Model B 4GB** |
| Camera | **Webcam Logitech C270 720p HD** |
| Pin | LiPo 3S 2200mAh 45C, giắc XT60 |
| Firmware FC | ArduCopter 4.7.3 (stable) |

Xem chi tiết và sơ đồ kết nối: **[../fc-backup/README.md](../fc-backup/README.md)**

---

## Giới hạn hiện tại

- Chỉ theo dõi **1 mục tiêu** tại một thời điểm
- Không có cảm biến độ sâu — khoảng cách ước tính qua kích thước bbox trên ảnh
- Chưa điều khiển độ cao (drone giữ cố định trong GUIDED mode)
- P-controller thuần — ổn định cho demo, cần PID cho bay thực chiến
