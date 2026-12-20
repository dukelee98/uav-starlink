# Đặc tả giao thức gói lệnh (ICD v1) – Dự án UAV qua Starlink (Phương án C)

- **Phiên bản:** `1` (`0x01`)
- **Phạm vi áp dụng:** Giao tiếp giữa phần mềm PC ↔ Gateway (UDP trong VPN) ↔ Board MCU (UART).
- **Thứ tự byte (Endianness):** Little-endian (`<` trong Python `struct`).
- **Cấu hình UART:** `115200 baud`, `8N1`, mức logic `3.3 V`. Gateway chuyển tiếp nguyên khung byte, không chỉnh sửa nội dung.

---

## 1. Cấu trúc phần đầu chung (Header – 10 byte)

Mọi gói tin trong hệ thống đều bắt đầu bằng 10 byte header giống nhau:

| Byte | Trường | Kiểu | Giá trị / Ý nghĩa |
| --- | --- | --- | --- |
| `0–1` | `magic` | `2 × uint8` | Cố định `0xA5`, `0x5A` để đồng bộ khung trên UART |
| `2` | `version` | `uint8` | Phiên bản ICD hiện tại = `1` |
| `3` | `type` | `uint8` | `0x01`: CMD, `0x02`: TELEM, `0x03`: PING, `0x04`: PONG |
| `4–5` | `seq` | `uint16` | Số thứ tự gói, tăng 1 sau mỗi gói gửi đi (tràn từ `65535` về `0`) |
| `6–9` | `t_ms` | `uint32` | Thời điểm gửi tính bằng mili-giây (`ms`) theo đồng hồ bên gửi |

---

## 2. Chi tiết từng loại gói tin

### 2.1. Gói `CMD` (`type = 0x01`) — PC → Board MCU
- **Tổng độ dài:** `21 byte`
- **Tần số gửi:** `20–50 Hz` (khuyến nghị `30 Hz`).

| Byte | Trường | Kiểu | Miền giá trị & Ý nghĩa |
| --- | --- | --- | --- |
| `0–9` | `header` | — | Header chuẩn (`type = 0x01`) |
| `10–11` | `tail` | `int16` | `-1000 … 1000` (0 = giữa) |
| `12–13` | `wing_L` | `int16` | `-1000 … 1000` (0 = giữa) |
| `14–15` | `wing_R` | `int16` | `-1000 … 1000` (0 = giữa) |
| `16–17` | `throttle` | `uint16` | `0 … 1000` (0 = tắt động cơ) |
| `18` | `flags` | `uint8` | `bit 0`: `ARM` (1 = kích hoạt), `bit 1`: `E-STOP` (1 = dừng khẩn cấp) |
| `19–20` | `crc` | `uint16` | `CRC-16/CCITT-FALSE` tính trên byte `0–18` |

### 2.2. Gói `TELEM` (`type = 0x02`) — Board MCU → PC
- **Tổng độ dài:** `27 byte`
- **Tần số gửi:** `10 Hz`.

| Byte | Trường | Kiểu | Miền giá trị & Ý nghĩa |
| --- | --- | --- | --- |
| `0–9` | `header` | — | Header chuẩn (`type = 0x02`) |
| `10–11` | `seq_ack` | `uint16` | Giá trị `seq` của gói `CMD` hợp lệ cuối cùng đã nhận |
| `12` | `mode` | `uint8` | `0`: `DISARMED`, `1`: `REMOTE`, `2`: `FAILSAFE` |
| `13–14` | `vbat_mV` | `uint16` | Điện áp nguồn đo được (mV), ví dụ `11850` = 11.85 V |
| `15–16` | `pwm_tail` | `uint16` | Độ rộng xung PWM đang xuất cho servo đuôi (`1000–2000 µs`) |
| `17–18` | `pwm_wing_L` | `uint16` | Độ rộng xung PWM đang xuất cho servo cánh trái (`1000–2000 µs`) |
| `19–20` | `pwm_wing_R` | `uint16` | Độ rộng xung PWM đang xuất cho servo cánh phải (`1000–2000 µs`) |
| `21–22` | `pwm_esc` | `uint16` | Độ rộng xung PWM đang xuất cho ESC (`1000–2000 µs`) |
| `23–24` | `link_age_ms` | `uint16` | Thời gian (ms) kể từ gói `CMD` hợp lệ cuối cùng |
| `25–26` | `crc` | `uint16` | `CRC-16/CCITT-FALSE` tính trên byte `0–24` |

### 2.3. Gói `PING` (`0x03`) và `PONG` (`0x04`) — Đo độ trễ RTT
- **Tổng độ dài:** `12 byte`
- **Cơ chế:** PC gửi `PING` chứa `seq` và `t_ms` hiện tại; phía nhận (Gateway hoặc MCU) lập tức phản hồi gói `PONG` giữ nguyên `seq` và `t_ms`, chỉ đổi `type` thành `0x04` và tính lại `crc`. PC tính $\text{RTT} = t_{\text{now}} - t_{\text{ms}}$.

| Byte | Trường | Kiểu | Ý nghĩa |
| --- | --- | --- | --- |
| `0–9` | `header` | — | Header chuẩn (`type = 0x03` hoặc `0x04`) |
| `10–11` | `crc` | `uint16` | `CRC-16/CCITT-FALSE` tính trên byte `0–9` |

---

## 3. Thuật toán kiểm tra lỗi & Quy tắc an toàn

### 3.1. CRC-16/CCITT-FALSE
- **Đa thức (Poly):** `0x1021`
- **Giá trị khởi tạo (Init):** `0xFFFF`
- **RefIn / RefOut:** `False` / `False`
- **XorOut:** `0x0000`
- **Kiểm chứng chuẩn:** Chuỗi ASCII `"123456789"` phải cho kết quả `0x29B1`.

### 3.2. Quy tắc xử lý trên Board MCU
1. **Quy đổi PWM:**
   - Servo: $\text{PWM}_{\text{servo}} = 1500 + \lfloor v / 2 \rfloor\ (\mu\text{s})$, giới hạn trong $[1000, 2000]$.
   - ESC: $\text{PWM}_{\text{esc}} = 1000 + \text{throttle}\ (\mu\text{s})$, giới hạn trong $[1000, 2000]$.
2. **Lọc gói:** Bỏ qua gói sai `magic`, sai `version`, sai `crc`, hoặc `seq` cũ hơn gói trước (kiểm tra bằng `(int16_t)(seq_new - seq_last) > 0` để xử lý tràn `uint16`).
3. **Failsafe cấp 1 (> 500 ms không có CMD hợp lệ):** Đưa 3 servo về `1500 µs`, hạ `throttle` về `0` (`1000 µs`).
4. **Failsafe cấp 2 (> 2000 ms không có CMD hợp lệ, hoặc nhận `E-STOP`, hoặc nhấn nút E-Stop vật lý):** Chuyển `mode = FAILSAFE (2)`, `throttle = 0`. Chỉ thoát khi PC gửi `ARM` chuyển từ `0 → 1` trong lúc `throttle == 0`.
5. **Khởi động:** Luôn vào `mode = DISARMED (0)` với `throttle = 0`.