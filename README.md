# visionbot-basic

Mục mở rộng OhStem (Yolo UNO, ORC Control Hub) cho robot Vision Bot, dùng ở học phần VisionBot-M2.1. Lệnh gọn theo kiểu Rover, một khối khởi tạo, robot đi và quay chính xác nhờ encoder và cảm biến góc.

Thiết kế đã chốt: `docs/decisions.md`.

Đang làm, chưa dùng được.

- Bước 1, lõi chuyển động Python (`vbot.py`): đã viết, đã kiểm trên mô phỏng, chưa chạy trên robot. Xem `docs/step1-motion-core.md` (API, cách thử trên robot bằng `tools/run_tests.py`).
- Bước 2, càng kẹp và cảm biến (`vbot.py`, `vbot_sensors.py`): đã viết, đã kiểm trên mô phỏng, chưa chạy trên robot. Xem `docs/step2-sensors.md` (API, `tools/run_tests.py --step 2`).
- Bước 3 (khối Blockly): chưa làm.
