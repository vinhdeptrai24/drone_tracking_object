# Hướng dẫn cài đặt trên Raspberry Pi

Mục tiêu: chạy hệ thống tracking headless (không màn hình) trên Raspberry Pi 4,
stream video về laptop qua browser, kết nối MAVLink với flight controller.

---

## 1. Copy project lên Pi

Từ laptop (thay địa chỉ IP phù hợp):

```bash
rsync -av --exclude env --exclude .venv --exclude __pycache__ \
  C:/Users/admin/Downloads/drone/object_tracking/ \
  pi@192.168.1.xxx:~/object_tracking/
```

> Không copy thư mục `env/` hay `.venv/` — chúng chứa binary của Windows, không dùng được trên Pi.

---

## 2. Cài packages hệ thống

```bash
sudo apt update
sudo apt install -y python3-opencv python3-numpy python3-venv

# Chỉ cần nếu dùng camera module CSI (ribbon):
sudo apt install -y python3-picamera2
```

> `python3-opencv` của Debian đã bao gồm CSRT/KCF — không cần cài thêm.

---

## 3. Tạo Python environment

```bash
cd ~/object_tracking
python3 -m venv --system-site-packages .venv
.venv/bin/pip install pymavlink scipy ultralytics
# scipy      : thuật toán Hungarian (identity guard)
# ultralytics: YOLOv8n detector
```

Kiểm tra:

```bash
.venv/bin/python -c "import cv2; print(cv2.__version__)"
.venv/bin/python -c "from scipy.optimize import linear_sum_assignment; print('scipy OK')"
```

---

## 4. Kiểm tra camera

**Camera module CSI:**

```bash
libcamera-hello --timeout 2000   # phải hiện preview, không có lỗi
```

Dùng `--source picam` khi chạy.

**Webcam USB (Logitech C270 hoặc tương tự):**

```bash
v4l2-ctl --list-devices
```

Dùng `--source /dev/video0` (hoặc số tương ứng).

Nếu báo lỗi permission: `sudo usermod -aG video $USER` rồi đăng xuất/đăng nhập lại.

---

## 5. Kiểm tra trước khi bay

```bash
.venv/bin/python tools/selftest.py
```

Kết quả mong đợi:

```
tracker  : PASS
accuracy : PASS
yaw signs: right=+30.0 deg/s  left=-30.0 deg/s  (PASS)
approach : small target -> forward=+0.17 m/s (PASS)
RESULT: PASS
```

Chạy smoke test ngắn có ghi log:

```bash
.venv/bin/python run.py --source /dev/video0 --headless \
    --max-seconds 20 --record runs/
ls runs/
```

---

## 6. Hiệu năng trên Pi

| Cấu hình | Pi 4 | Pi 5 |
|---|---|---|
| CSRT, 640×480 | ~10–15 fps | ~25–30 fps |
| **KCF, 640×480** | **~25 fps** | ~30 fps |
| CSRT, `--track-scale 0.5` | ~20–25 fps | ~30 fps |

**Khuyến nghị cho Pi 4:** dùng `--tracker kcf` để đạt gần 30 fps.

---

## 7. Tự động khởi động (autostart)

Tạo file `/etc/systemd/system/drone-tracker.service`:

```bash
sudo nano /etc/systemd/system/drone-tracker.service
```

Nội dung:

```ini
[Unit]
Description=Drone Object Tracker
After=network.target

[Service]
User=pi
WorkingDirectory=/home/pi/object_tracking
ExecStart=/home/pi/object_tracking/.venv/bin/python run.py \
    --source /dev/video0 \
    --detector yolo \
    --identity-guard \
    --tracker kcf \
    --headless \
    --stream-port 8080 \
    --mavlink /dev/ttyACM0 \
    --enable-control \
    --record /home/pi/object_tracking/runs
Restart=on-failure
RestartSec=5

[Install]
WantedBy=multi-user.target
```

Kích hoạt:

```bash
sudo systemctl daemon-reload
sudo systemctl enable drone-tracker    # tự chạy mỗi lần boot
sudo systemctl start drone-tracker     # chạy ngay bây giờ
```

Các lệnh hữu ích:

```bash
sudo systemctl status drone-tracker    # kiểm tra đang chạy không
sudo systemctl stop drone-tracker      # dừng
sudo systemctl restart drone-tracker   # khởi động lại
journalctl -u drone-tracker -f         # xem log realtime
```

---

## 8. Theo dõi từ laptop

Sau khi Pi khởi động và service chạy, mở browser trên laptop:

```
http://<PI_IP>:8080
```

Hiện live stream với HUD: trạng thái tracking, FPS, guard status, vận tốc Kalman.

---

## 9. Kết nối flight controller

```bash
# Dry-run: chỉ log lệnh, không gửi thật
.venv/bin/python run.py --source /dev/video0 --mavlink /dev/ttyACM0

# Gửi lệnh thật (cần drone ở GUIDED mode và đã arm)
.venv/bin/python run.py --source /dev/video0 --mavlink /dev/ttyACM0 --enable-control
```

Nếu báo lỗi permission trên `/dev/ttyACM0`:

```bash
sudo usermod -aG dialout $USER
```

---

## 10. Quy trình bay thực tế

```
Pi bật nguồn
    ↓ (~10 giây)
drone-tracker.service tự chạy
    ↓
Mở laptop browser → http://<PI_IP>:8080  (xem live stream)
    ↓
Bật tay cầm FlySky i6, arm drone, cất cánh thủ công (Stabilize)
    ↓
Gạt CH6 về vị trí GUIDED
    ↓
Tracking tự động bám mục tiêu (drone xoay + tiến/lùi)
    ↓
Gạt CH6 về Stabilize/Loiter → giành lại quyền điều khiển bất cứ lúc nào
```

> **An toàn:** lệnh MAVLink chỉ có hiệu lực khi drone đang ở GUIDED mode và đã arm.
> Switching về Stabilize/Loiter ngay lập tức vô hiệu hóa tracking.

---

## 11. Xử lý lỗi thường gặp

| Lỗi | Nguyên nhân | Giải pháp |
|---|---|---|
| Camera không tìm thấy | Chưa cắm hoặc sai device | `v4l2-ctl --list-devices` |
| `permission denied` trên camera | Chưa thêm vào group video | `sudo usermod -aG video $USER` |
| `permission denied` trên `/dev/ttyACM0` | Chưa thêm vào group dialout | `sudo usermod -aG dialout $USER` |
| FPS thấp | Camera ở chế độ YUYV thay MJPG | Thêm `--fourcc MJPG` |
| `Unable to configure stream` | Tiến trình khác đang dùng camera | `pgrep -af python` rồi kill |
