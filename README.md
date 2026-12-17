# uav-starlink
Đồ án điều khiển UAV mô hình qua Starlink – nhóm 5 người
# UAV qua Starlink (`uav-starlink`)

Đồ án điều khiển UAV mô hình cánh bằng (3 servo + 1 ESC) từ chương trình trên PC qua đường truyền Starlink, kèm tay điều khiển RC dự phòng.

## Cấu trúc thư mục
- `docs/`: Tài liệu giao thức (`ICD.md`), tiến độ từng nhóm (`progress/`), số liệu đo (`measurements/`).
- `protocol/`: Thư viện đóng/mở gói lệnh dùng chung (Python & C) và `test_vectors.json`.
- `pc/`: Phần mềm điều khiển trên máy tính và bộ giả lập drone.
- `comm/`: Cầu nối UDP–UART trên Raspberry Pi, mẫu cấu hình VPN, script đo mạng.
- `firmware/`: Mã nguồn board điều khiển (PlatformIO).
- `hardware/`: Danh sách linh kiện (BOM), sơ đồ đi dây.
