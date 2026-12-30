# visionbot-basic

Mục mở rộng OhStem (Yolo UNO, ORC Control Hub) cho robot Vision Bot, dùng ở học phần VisionBot-M2.1. Lệnh gọn theo kiểu Rover, một khối khởi tạo, robot đi và quay chính xác nhờ encoder và cảm biến góc.

Thiết kế đã chốt: `docs/decisions.md`.

Đang làm. Ngày 21/12/2026 đã chạy trên robot thật phần di chuyển và line 5 mắt; càng, siêu âm, màu chưa chạy. Bảng độ hoàn thiện theo từng quyết định: `docs/completeness.md`.

- Bước 1, lõi chuyển động Python (`vbot.py`): đã viết, đã kiểm trên mô phỏng, đã chạy bộ đo trên robot lượt pin đầy (đo bằng camera). Xem `docs/step1-motion-core.md` (API, cách thử trên robot bằng `tools/run_tests.py`).
- Bước 2, càng kẹp và cảm biến (`vbot.py`, `vbot_sensors.py`): đã viết, đã kiểm trên mô phỏng; line đã chạy trên robot, bộ đo bước 2 chưa chạy. Xem `docs/step2-sensors.md` (API, `tools/run_tests.py --step 2`).
- Bước 3, khối Blockly (`definition.js`, `toolbox.xml`, `languages/`): đã cài vào app OhStem từ `main` và chạy khối di chuyển, khối line trên robot. Xem `docs/step3-blocks.md`.
- Nhóm "Kiểm tra (debug)" (24/12): quay bánh theo số vòng (kê bánh khỏi mặt bàn) và xem điện áp pin; đã kiểm trên mô phỏng, chưa chạy trên robot.

## Cài vào app.ohstem.vn

1. Mở [app.ohstem.vn](https://app.ohstem.vn), chọn thiết bị Yolo UNO (ORC Control Hub), nối robot qua Bluetooth hay USB.
2. Bấm **MỞ RỘNG** (trong danh sách nhóm khối).
3. Dán link repo vào ô tìm: `https://github.com/kdi-curriculum/visionbot-basic`, chọn extension **VISION BOT** hiện ra.
4. Nhóm **VISION BOT** (màu xanh mòng két) hiện trong danh sách khối. Kéo khối "khởi tạo Vision Bot bánh trái E1 bánh phải E2" lên đầu chương trình.
5. Khi nạp chương trình, app chép các file Python trong mục `libs` của `config.json` (`vbot.py`, `vbot_sensors.py`, `vbot_mdv2.py`, `vbot_imu.py`) vào robot, như với extension Rover.

Cách dùng các khối: hướng dẫn giáo viên `docs/guide-teacher.md` (chuẩn bị robot, cách các khối chạy, dòng nhắc `VisionBot: ...`), thẻ khối cho học sinh `docs/guide-student.md` (kèm ví dụ).

App chỉ đọc nhánh mặc định (`main`), không nhận link nhánh khác (đã thử 21/12). Muốn thử một nhánh chưa merge thì đóng gói zip rồi dùng nút **Tải lên file zip** trong MỞ RỘNG, cách làm ở `docs/step3-blocks.md`, mục "Thử trên robot".

Cài chung với extension VISION BOT của Thuận (`rnd-kdi/visionbot_espcam`) được: tên file Python, tên khối và đối tượng (`robot`) khác nhau. Hai nhóm khối cùng tên VISION BOT; nhóm của thư viện này có màu xanh mòng két và khối "khởi tạo Vision Bot" ở trên cùng. Không dùng khối của hai extension trong cùng một chương trình vì cả hai cùng điều khiển hai bánh.

## Kiểm khi chưa có robot

`tests/run_all.sh` chạy mọi bài kiểm không cần robot: cú pháp JS, khối Blockly (mỗi bản Blockly có trong `NODE_PATH`), Python sinh từ khối chạy trên mô phỏng, mô phỏng lõi chuyển động, cảm biến, bộ đo, camera, và `mpy-cross` cho các file robot chạy. Thiếu công cụ nào thì bài đó báo `SKIP`, không báo lỗi. Cách cài công cụ và biến môi trường ghi ở đầu script.

```bash
tests/run_all.sh                    # mọi bài chạy được trên máy này
tests/run_all.sh sim_motion blocks_blockly9   # chỉ vài bài
```

GitHub Actions (`.github/workflows/tests.yml`) chạy script này trên mỗi PR, cài đủ công cụ, và coi `SKIP` là lỗi.
