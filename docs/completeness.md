# Độ hoàn thiện thư viện visionbot-basic (rà 22/12/2026)

Đối chiếu `main` (dc94ab1) với `docs/decisions.md` (Q1–Q18) và ba tài liệu bước (`step1-motion-core.md`, `step2-sensors.md`, `step3-blocks.md`).

## Nguồn bằng chứng

- **Code:** `main` dc94ab1. PR #4 (`fix/smooth-low-speed`, head eee29e6, chưa merge) sửa bộ điều khiển bánh; các ô "PR #4" dưới đây chỉ ghi nó sửa gì, không tính là đã xong.
- **Robot thật** `ohstem-yolo-uno-ec34`, 21/12/2026:
  - **Bench 19:35–20:30**: code chuyển động giống `main` (PR #5 không đổi `vbot.py`). Pin 7,3 đến 7,5 V, tức chưa có lượt pin yếu. Đo bằng camera trên cao, chưa đo bằng thước. File: `results/q17_20261221_193524_full.csv`, `results/q17_20261221_camera.csv` (thư mục `results/` không đưa vào git).
  - **App OhStem 22:00–23:25**: extension ở `main` dc94ab1, app nạp 4 file Python qua BLE (khoảng 5 phút). Chạy các chương trình dò line bằng khối. Nhật kí: `results/handoff/BAN-GIAO.md`, `results/handoff/linefollow/NHAT-KY-CHAY.md`.
  - Trace và A/B của PR #4: `results/trace/v2_*`. Đó là code của PR #4, không phải `main`.

Chú thích:

- **Code:** đã làm / làm dở / chưa làm.
- **Robot:** đã chạy (có số đo hay có quan sát) / chạy một phần / chưa chạy.

## Bảng theo quyết định

| Mục | Code | Robot | Bằng chứng, còn lại |
|---|---|---|---|
| Q1 Extension mới, repo riêng, file `vbot*.py` | đã làm | đã chạy | App cài extension ở `main`, nạp thư viện qua BLE, chạy được. Driver động cơ dùng lại của Thuận; driver cảm biến góc tự viết (chờ Thắng, xem dưới) |
| Q2 Phạm vi: di chuyển, cảm biến, càng; encoder bù lực | đã làm | chạy một phần | Càng, siêu âm, màu chưa chạy trên robot |
| Q3 Encoder giữ tốc từng bánh, tự tăng duty | đã làm | đã chạy | Tốc độ 10 lệch -1,4%, tốc độ 50 lệch -1,0/+1,4% (`docs/gearbox.md` mục 3) |
| Q3 Quay: gyro quyết định lúc dừng, hãm sớm, nhích xung | đã làm | đã chạy | Xem bảng Q18. Quay 180° lố 2,2 đến 4,1° (camera); PR #4 thêm `turn_sync`, `gyro_scale` |
| Q3 Đi thẳng: encoder đo quãng, gyro giữ hướng | đã làm | đã chạy | Lệch ngang dưới 2,5 cm ở 30 cm. Lùi 20 cm tốc độ 10 xoay 5,6 và 11,6° (camera). PR #4 sửa tích phân giữ hướng |
| Q3 Bánh bị chặn: dừng sau thời gian tối đa, in lí do | đã làm | chưa chạy | Chờ Thắng giữ bánh bằng tay |
| Q3 Cảm biến góc hỏng thì quay theo encoder | đã làm | đã chạy | Giả hỏng `frozen`, `weak`, `jumpy`: robot chuyển sang encoder, `gyro_ok=0`. Quay thật 71 đến 80° so với đích 90°. Chạy dò line, robot bị kẹt mà bánh vẫn quay thì báo nhầm là "cảm biến góc hỏng"; PR #4 tách thành lỗi mềm |
| Q4, Q5 Một khối khởi tạo, chọn cổng E1/E2, tự đảo bánh phải | đã làm | đã chạy | Chương trình app dùng `vbot_setup`; chiều bánh đúng |
| Q5 Hiệu chỉnh gyro 1 giây có LED; bị động thì hiệu chỉnh lại | đã làm | chạy một phần | Hiệu chỉnh chạy ở mỗi `setup()`. Chưa thử lắc robot lúc hiệu chỉnh, chưa ghi lại màu LED |
| Q5 Cảm biến, càng tự khởi tạo lần dùng đầu | đã làm | chạy một phần | Line chạy được. Siêu âm, màu, càng chưa chạy |
| Q5 Quên khối khởi tạo thì tự khởi tạo, in nhắc | đã làm | chưa chạy | |
| Q6 Sáu khối di chuyển (cm, độ, giây, chạy mãi, hai bánh, dừng) | đã làm | đã chạy | Khối đi N cm, quay N độ, chạy mãi, hai bánh, dừng: chạy trong app. Đi N giây: chỉ chạy qua bench (Python), chưa chạy bằng khối |
| Q7 Quãng đường, góc quay, đặt lại | đã làm | đã chạy | Dùng trong chương trình đưa robot về chỗ xuất phát (`pos.py`, app 21/12) |
| Q8 Một khối "[mở/đóng] càng trong N giây" (29/12, thay cách tự dừng theo rung IMU) | đã làm | chưa chạy | Số 2 giây là tạm (R&D đo 13/10 trên M4: mở 2,2, đóng 2,3 giây). Q17 cần ít nhất 2 robot. 24/12: thêm khối chọn cổng (mặc định M3), đảo chiều, chưa chạy |
| Q9 Càng tự dừng bánh trước khi chạy; gọi lại cùng lệnh chạy đủ giây (29/12, thay nhớ trạng thái và siết một nhịp) | đã làm | chưa chạy | Cách hiểu Q9 "chưa hỏi lại" (chờ Thắng xác nhận) |
| Q10 Line 5 mắt: so mẫu, đọc một mắt | đã làm | đã chạy | Nhiều lượt dò line trong app. Số thô trên robot: nền khoảng 3.900, vạch 2.100 đến 2.600, nên ngưỡng 3.000 đúng. Chưa biết đèn trắng có làm đổi số không |
| Q11 Siêu âm: hai khối, tự dò chân, lưu cặp chân, 999 khi hỏng | đã làm | chưa chạy | |
| Q12 Màu: đọc, so với biến, so với đỏ/xanh lá/xanh dương | đã làm | chưa chạy | Bảng màu có sẵn là số của Thuận, chưa đo với giấy sa bàn |
| Q13 Toolbox: một nhóm, 5 nhãn, icon đầu khối, giá trị mẫu, `vi.js`/`en.js` | làm dở | đã chạy | App hiện đủ 18 khối, 5 nhãn, icon đầu khối. Ô nhóm trong danh sách nhóm không có icon robot (chưa rõ nguyên nhân). Hai nhóm cùng tên VISION BOT khi cài chung với Thuận (chờ Thắng) |
| Q14 Chờ xong, phanh rồi nhả, lệnh mới thay lệnh cũ | đã làm | đã chạy | Chương trình dò line gọi `set_wheels` liên tục, rồi `stop` |
| Q14 "dừng" từ sự kiện nút BOOT; nút dừng của app tắt bánh, càng | đã làm | chưa chạy | |
| Q15 Thang 0–100, 100 ≈ 200 RPM | đã làm (số tạm) | chạy một phần | Tốc độ 100 trong 1 giây ra 759 đến 792 độ/giây, nhưng lệnh đó còn đang tăng tốc nên chưa đo được tốc tối đa (`docs/gearbox.md` mục 3, 6). Chưa có lượt pin yếu |
| Q15 Tốc độ 1, 2 vẫn chạy (bám vị trí) | đã làm | đã chạy | Tốc độ 1: bánh phải đứng 1.220 ms (không đạt). Tốc độ 2: 550 ms (đạt). PR #4 đổi sang xung đều |
| Q15 Quay tự giảm tốc gần đích | đã làm | đã chạy | Quay 90° tốc độ 50 mất 1,2 đến 1,3 giây |
| Q16 Repo `kdi-curriculum/visionbot-basic`, public | đã làm | | Repo public, có PR #1–#5. Nhật kí 21/12 không ghi app cài bằng link hay zip |
| Q17 Bước 1: bộ đo `run_tests.py` | đã làm | chạy một phần | Lượt pin đầy, đo bằng camera: tốc độ, 30 cm, quay 90/180/360 mỗi góc 5 lần, giả hỏng gyro. Chưa đo: 100 cm (không đủ chỗ), chặn bánh, pin yếu, đo bằng thước |
| Q17 Bước 2: bộ đo càng, siêu âm, màu, line (`--step 2`) | đã làm | chưa chạy | |
| Q17 Bước 3: cài app, chạy bằng khối | đã làm | chạy một phần | Đã cài, đã chạy khối di chuyển và line. Chưa chạy khối càng, siêu âm, màu, đi N giây |
| Q18 Mức nghiệm thu | | chạy một phần | Bảng dưới |

**Thêm sau lượt rà này:** Q19 (24/12, nhóm kiểm tra phần cứng: quay bánh theo số vòng, điện áp pin): code đã làm, đã kiểm trên mô phỏng, chưa chạy trên robot.

Q20 (30/12, khối "đặt tốc độ" và `set_speed()`, icon theo loại lệnh, mũi tên trong ô hướng, chữ khối mới, bỏ "M2.1" ở chỗ người dùng thấy): code đã làm, đã kiểm bằng Blockly trên Node và mô phỏng, đã xem ảnh khối trong trang app; chưa cài thử bằng link hay zip, chưa chạy trên robot. Bảng trên ghi theo bản khối 22/12.

### Q18 trên robot (main, pin 7,3 đến 7,5 V, camera)

Camera sai khoảng ±3% về quãng và tới khoảng 1,5° về hướng ở phía xa ô (`docs/gearbox.md` mục 5). Vì vậy các dòng sát mức phải đo lại bằng thước.

| Phép đo | Mức | Kết quả | Kết luận |
|---|---|---|---|
| Đi tới 30 cm × 3 | ±1 cm | camera 33,2 / 32,8 / 33,5; encoder 30,4 / 29,9 / 29,6 | chưa kết luận: camera và encoder lệch nhau khoảng 10% khi tiến (`gearbox.md` mục 5), cần thước |
| Đi lùi 30 cm × 3 | ±1 cm | camera 28,5 / 26,3 / 25,8; encoder 29,8 / 29,6 / 29,7 | như trên |
| Đi 100 cm | ±2 cm, ngang 3 cm | chưa đo (không đủ chỗ) | chưa đo |
| Quay 90° × 5 | ±2° | 91,3 / 91,6 / 90,6 / 92,3 / 90,5 | 4/5 đạt, lượt 92,3° cần đo lại |
| Quay 180° × 5 | ±2° | 183,3 / 182,4 / 182,2 / 184,1 / 182,7 | không đạt (lố). Bản 080c4c9 của PR #4: 3/3 lượt trong ±2° |
| Quay 360° × 5 | ±3° | lố 3,3 / 2,9 / 2,0 / 2,6 / 2,8 | 4/5 đạt |
| Tốc độ 1, 2 | không bánh nào đứng quá 1 giây | 1.220 ms / 550 ms | tốc độ 1 không đạt. Bản 080c4c9 của PR #4 trên robot: tốc độ 1 đứng 410 và 510 ms, tốc độ 2 đứng 210 ms |
| Tốc độ 10 | lệch tối đa 20% | -1,4% | đạt |
| Pin yếu so với pin đầy | | chưa đo | chưa đo |

## Câu kĩ thuật tự chốt (theo mục "Trạng thái" của decisions)

| Câu | Code | Robot | Ghi chú |
|---|---|---|---|
| Tên file Python, tên hàm | đã làm | | `vbot.py`, `vbot_sensors.py`, `vbot_mdv2.py`, `vbot_imu.py`; tiền tố khối `vbot_` |
| Ngưỡng so màu | đã làm | chưa chạy | Tỉ lệ màu 0,03, độ sáng 0,35 (log) |
| Lưu cặp chân siêu âm vào bộ nhớ | đã làm | chưa chạy | `vbot_config.json`, khoá `sonar` |
| Lưu tham số robot vào bộ nhớ (`turn_ratio`, `lead`) | chưa làm | | step1 để lại tới khi có số đo nhiều robot; tự chốt giữ nguyên, xem "Các nhóm việc" |

## Ngoài decisions

| Mục | Trạng thái | Ghi chú |
|---|---|---|
| Tài liệu cho giáo viên và học sinh | chưa làm | README chỉ có cách cài. PR riêng (dưới) |
| Chạy tự động mọi bài kiểm (mô phỏng, khối, `mpy-cross`) | chưa làm | Mỗi file test chạy tay riêng, chưa có CI. PR riêng (dưới) |
| Sửa 5 GA M2.1, bài 1, chương trình mẫu sa bàn theo lệnh mới (Q6 "kéo theo") | chưa làm | Nằm ở repo vision-bot, ngoài repo này. Theo nguyên tắc sau Q12 thì bài học chỉnh theo lệnh sau |
| Nạp bản gộp qua BLE raw REPL | đã chạy | 21/12 nạp được qua BLE (khoảng 6 phút) và qua USB-C (2 giây), không gặp `MemoryError` |
| Dò line (thuật toán, giá cảm biến) | đang làm | Thread khác, nhánh `research/line-follow`; ngoài đợt rà này |

## Các nhóm việc

- **Khối Blockly:** không còn mục code nào chốt mà chưa làm. Icon ô nhóm chỉ sửa được khi thử trong app (cần biết app đọc `icon` thế nào), còn tên nhóm chờ Thắng. Không mở PR.
- **Cảm biến:** code đủ theo Q8–Q12. Phần còn lại là đo trên robot (số giây của càng, bảng màu, đèn trắng với line). Không mở PR. Lưu `turn_ratio`, `lead` vẫn để sau như step1 đã chốt: số này thuộc bộ điều khiển bánh (PR #4 đang đổi), và step1 đặt điều kiện là có số đo nhiều robot.
- **Tài liệu cho giáo viên, học sinh:** PR #8 (`docs/guide-teacher.md`, `docs/guide-student.md`).
- **Test:** PR #7 (`tests/run_all.sh`, GitHub Actions trên mỗi PR).

## Chờ Thắng quyết

1. Q1 ghi "dùng lại driver cảm biến góc của Thuận", nhưng step1 tự đọc thẳng gyro Z thay cho `angle_sensor.py` (Madgwick, cập nhật chậm, nuốt lỗi I2C). Thắng có đồng ý không?
2. Tên nhóm khối trùng "VISION BOT" với extension của Thuận khi cài chung. Giữ tên, hay đổi (ví dụ "VISION BOT M2.1")?
3. Câu chữ trên khối chưa theo "động từ trước" (nguyên văn Q6, Q7, Q10–Q12), ví dụ "bánh trái _ bánh phải _". Giữ, hay đổi thành "quay bánh trái _ bánh phải _"...?
4. Q9: cách hiểu "khối càng tự dừng hai bánh, chờ robot đứng yên rồi mới chạy càng" ghi là "chưa hỏi lại". Có đúng ý không?
5. Q18 không đặt mức cho chế độ dự phòng khi cảm biến góc hỏng. Robot 21/12 quay 71 đến 80° khi đích là 90°. Có cần mức nghiệm thu cho chế độ này không, mức bao nhiêu?
6. Sửa 5 GA M2.1, bài 1 và chương trình mẫu sa bàn theo lệnh mới (Q6 "kéo theo") ở repo vision-bot: ai làm, làm lúc nào?
7. Mục "Trạng thái" của decisions vẫn ghi "chờ Thắng xác nhận đã thống nhất" Q1–Q18.

## Cần chạy trên robot thật

Việc tay của Thắng đã ghi trong `results/handoff/BAN-GIAO.md` vẫn giữ (thước 30 cm, giữ bánh, pin yếu; quay bánh 10 vòng đã đo 24/12). Danh sách đủ:

- **Bước 1, sau khi chốt PR #4:** đo lại bằng thước đi 30 cm tới và lùi, vì camera và encoder lệch nhau khoảng 10% (tính với 1.152; theo 1.092 còn 3 đến 6% khi tiến). Số xung mỗi vòng đã chốt 24/12 là 1.092 (`gearbox.md` mục 2), đo thêm trên robot khác. Đi 100 cm (cần chỗ dài 1,3 m). Chặn bánh trái, bánh phải. Đo lại quay 180°. Đo tốc độ 1 bằng bản cuối của PR #4. Làm lại toàn bộ lúc pin yếu (khoảng 6,8 V). Đo tốc tối đa để chốt `RPM_AT_SPEED_100` (`gearbox.md` mục 6).
- **Bước 2** (`run_tests.py --step 2`): đo càng trên ít nhất 2 robot, mỗi robot cả pin đầy và pin yếu (2 giây có đủ hành trình không). Siêu âm: dò chân, đo ở 10, 30, 50 cm. Màu: học rồi so chéo 5 màu, lấy số để thay bảng màu có sẵn. Line: đọc số khi đèn trắng tắt và khi bật.
- **Bước 3, trong app:** chạy bằng khối các phần còn thiếu (đi N giây, càng, siêu âm, màu, sự kiện nút BOOT dừng, nút dừng của app tắt bánh và càng). Xem ô nhóm VISION BOT có icon không khi cài bằng link từ `main`.
- **Khởi tạo:** lắc robot lúc hiệu chỉnh (đèn đỏ, hiệu chỉnh lại); bỏ khối khởi tạo (in nhắc, tự khởi tạo).
