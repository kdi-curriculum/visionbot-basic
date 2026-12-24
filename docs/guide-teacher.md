# Hướng dẫn giáo viên: khối VISION BOT (visionbot-basic)

Dùng cho học phần VisionBot-M2.1, robot Vision Bot chạy Yolo UNO trên app [app.ohstem.vn](https://app.ohstem.vn). Bản cho học sinh: [`guide-student.md`](guide-student.md). Thiết kế đầy đủ: [`decisions.md`](decisions.md); đã làm tới đâu và đã chạy trên robot chưa: [`completeness.md`](completeness.md).

## 1. Chuẩn bị robot

| Bộ phận | Cắm vào | Ghi chú |
|---|---|---|
| Bánh trái, bánh phải | E1, E2 | Cắm khác thì chọn lại cổng trên khối khởi tạo. Chiều quay bánh phải thư viện tự đảo |
| Càng kẹp | M4 | |
| Cảm biến line 5 mắt (có cảm biến màu và đèn trắng) | I2C | Mắt S1 ở bên trái robot khi nhìn từ sau ra trước |
| Cảm biến khoảng cách (siêu âm) | Trig D7, Echo D8 | Cắm ngược D8/D7 vẫn chạy. Cắm chân khác thì lần đầu robot tự dò, chậm hơn khoảng 0,3 giây |
| Cảm biến góc (MPU6050) | trên mạch | Không cần khối riêng |

- Pin: sạc đầy trước buổi học. Thư viện tự tăng lực khi pin yếu, nhưng mức chính xác mới đo lúc pin đầy (xem `completeness.md`).
- Sàn: phẳng, tránh đường ron gạch khi cho robot quay tại chỗ (bánh hay kẹt ở ron).

## 2. Cài extension

1. Mở app.ohstem.vn, chọn Yolo UNO, nối robot qua Bluetooth hay cáp USB.
2. Bấm **MỞ RỘNG**, dán `https://github.com/kdi-curriculum/visionbot-basic`, chọn **VISION BOT**.
3. Nhóm **VISION BOT** màu xanh mòng két hiện trong danh sách nhóm. Khối "khởi tạo Vision Bot" nằm trên cùng.
4. Lần nạp chương trình đầu tiên, app chép 4 file thư viện (`vbot.py`, `vbot_sensors.py`, `vbot_mdv2.py`, `vbot_imu.py`) lên robot. Qua Bluetooth mất khoảng 5 phút (đo 21/12), qua cáp USB nhanh hơn nhiều. Các lần sau chỉ nạp chương trình.

App cũng có extension VISION BOT của anh Thuận (màu xanh đậm, cho M2.2, M3). Hai nhóm cùng tên. Trong một chương trình chỉ dùng khối của một nhóm, vì cả hai cùng điều khiển hai bánh.

## 3. Cách các khối chạy

**Khởi tạo.** Đặt "khởi tạo Vision Bot bánh trái E1 bánh phải E2" đầu chương trình (dưới "khi Yolo UNO khởi động"). Khối mất khoảng 1,2 giây để hiệu chỉnh cảm biến góc. Robot phải đứng yên lúc đó, không cầm, không chạm.

| Đèn trên mạch | Nghĩa |
|---|---|
| vàng | đang hiệu chỉnh |
| xanh lá (0,2 giây) | xong |
| đỏ | robot bị động lúc hiệu chỉnh, đang hiệu chỉnh lại (tối đa 4 lần) |

Quên khối khởi tạo thì khối di chuyển đầu tiên tự khởi tạo với E1, E2 và in nhắc. Line, siêu âm, màu, càng không cần khối khởi tạo riêng.

**Khối chờ xong và khối chạy mãi.**

| Loại | Khối | Hành vi |
|---|---|---|
| Chờ xong | đi N cm, quay N độ, đi trong N giây, mở/đóng càng | Chạy xong mới tới khối sau, xong thì phanh |
| Chạy mãi | "di chuyển [hướng] tốc độ", "bánh trái _ bánh phải _" | Chạy tiếp ngay khối sau; robot giữ tốc độ tới khi có lệnh di chuyển khác hay "dừng" |
| Dừng | "dừng" | Phanh rồi nhả bánh, cắt mọi lệnh đang chạy, kể cả càng và lệnh đang chờ ở khối sự kiện khác |

Lệnh mới thay lệnh cũ, không chạy chồng. Ví dụ: sự kiện "khi nhấn nút BOOT: dừng" cắt được một lệnh "đi 100 cm" đang chạy; lệnh bị cắt kết thúc ngay và chương trình chạy khối sau nó.

**Số trên khối.**

- Tốc độ 0 đến 100. Tốc độ 50 khoảng 34 cm/giây, tốc độ 100 khoảng 68 cm/giây (số tạm, chốt sau khi đo lúc pin yếu). Tốc độ 1, 2 vẫn chạy rất chậm.
- Số âm ở ô cm, độ, giây, tốc độ: thư viện lấy trị tuyệt đối, hướng do danh sách thả xuống quyết định. Chỉ "bánh trái _ bánh phải _" nhận số âm (bánh quay lùi), từ -100 đến 100.
- Ô số để 0: khối xong ngay, robot không chạy.
- Quay N độ luôn chậm lại gần đích, kể cả khi chọn tốc độ 100.
- "quay N độ" chỉ quay tại chỗ. Muốn rẽ cong thì dùng "bánh trái _ bánh phải _" với hai số khác nhau.
- "góc quay của robot": quay phải là số dương. "quãng đường đã đi": đi lùi thì giảm. Cả hai tính từ lúc khởi tạo hay từ khối "đặt lại quãng đường và góc về 0".

**Càng kẹp.** "[mở/đóng] càng" tự dừng hai bánh, chờ robot đứng yên, rồi mới chạy càng. Càng tự dừng khi chạm vật hay hết hành trình (dựa vào độ rung đo bằng cảm biến góc), tối đa 3,5 giây. Gọi "đóng càng" khi càng đã đóng thì càng chỉ siết thêm một nhịp ngắn. Lúc càng chạy, robot phải đứng yên và không ai chạm vào robot, vì tay chạm làm sai phép đo rung.

**Line 5 mắt.** "cảm biến line đọc giá trị S3" trả 1 khi mắt S3 thấy vạch đen, 0 khi thấy nền. Khối "phát hiện S1 … S5" đúng khi cả 5 mắt khớp hình đã chọn. Đo 21/12 trên sa bàn: nền khoảng 3.900, vạch đen 2.100 đến 2.600, ngưỡng thư viện là 3.000. Băng keo màu sẫm ở mép thảm và sàn xám ngoài thảm cũng bị đọc là vạch.

**Siêu âm.** "đọc cảm biến khoảng cách (cm)" đo được từ 2 đến 400 cm. Ngoài khoảng đó, hay không có cảm biến, khối trả 999. Lần đọc đầu chậm hơn vì robot dò chân cắm; cặp chân tìm được lưu vào file `vbot_config.json` trên robot.

**Màu.** Robot học màu bằng biến: đặt cảm biến lên giấy màu, chạy "đặt biến màu_do thành (cảm biến màu)". Sau đó "đang thấy màu (màu_do)" đúng khi màu đang thấy gần màu đã lưu, kể cả khi tối hơn khoảng 20%. Khối "đang thấy màu [đỏ/xanh lá/xanh dương]" không cần học trước. Đèn trắng của cảm biến tự bật.

- Biến mất khi tắt robot hay chạy lại chương trình: học lại mỗi lần.
- Hai màu học gần nhau (hai sắc xanh) có thể cùng báo đúng.
- Bảng màu có sẵn là số đo của R&D, chưa đo với giấy sa bàn KDI. Học bằng biến thì chắc hơn.

**Vòng lặp.**

- "lặp lại mãi" của app tự chờ khoảng 50 ms mỗi vòng.
- "lặp lại cho đến khi / khi": extension tự chèn một lần chờ 25 ms mỗi vòng. Vì vậy vòng "lặp lại cho đến khi cảm biến khoảng cách < 20 cm" với thân rỗng vẫn chạy đúng: robot giữ tốc độ và vẫn dừng được.
- "lặp lại N lần", "đếm từ … tới" không được chèn. Nếu thân vòng chỉ đọc cảm biến mà không có khối di chuyển hay khối chờ, bánh không được điều khiển trong lúc vòng chạy. Thêm một khối "chờ" ngắn (khoảng 20 ms) vào thân vòng.

## 4. Dòng nhắc trong cửa sổ terminal của app

Thư viện in các dòng bắt đầu bằng `VisionBot:`. Chương trình vẫn chạy tiếp, không bị dừng vì lỗi.

| Dòng in | Nghĩa | Làm gì |
|---|---|---|
| `chưa có khối khởi tạo, tự khởi tạo (bánh trái E1, bánh phải E2)` | Thiếu khối khởi tạo | Thêm khối khởi tạo đầu chương trình |
| `robot bị động khi hiệu chỉnh cảm biến góc, hiệu chỉnh lại` | Robot bị chạm lúc khởi tạo | Để robot yên trên sàn |
| `robot vẫn bị động khi hiệu chỉnh, góc có thể trôi` | Hiệu chỉnh 4 lần vẫn bị động | Chạy lại chương trình, không chạm robot |
| `không thấy cảm biến góc, ...` / `cảm biến góc không đọc được, ...` | Không đọc được MPU6050 | Robot vẫn quay theo encoder nhưng kém chính xác; báo người phụ trách robot |
| `cảm biến góc hỏng (...), từ giờ quay theo encoder ...` | Cảm biến góc đọc bất thường, hay robot bị kẹt mà bánh vẫn quay | Kiểm robot có bị vướng không; chạy lại chương trình để dùng lại cảm biến góc |
| `dừng vì bánh trái bị chặn (2.0 giây không quay)` (hay bánh phải) | Bánh bị giữ, kẹt vật | Gỡ vật kẹt, kiểm dây bánh |
| `dừng vì hết giờ ...` | Lệnh chạy quá lâu so với dự tính | Thường do kẹt hay pin quá yếu |
| `quay chưa tới đích, còn sai ... độ` | Quay xong còn sai quá 2 độ | Sàn trơn, ron gạch; thử quay chậm hơn |
| `dừng vì lỗi kết nối với mạch động cơ ...` / `dừng vì mất kết nối với mạch động cơ` | Lỗi I2C, dây lỏng | Kiểm dây I2C, khởi động lại robot |
| `không thấy cảm biến line 5 mắt (I2C 0x24) ...` | Thiếu mạch line hay dây lỏng | Cắm lại; robot tự thử nối lại mỗi 2 giây |
| `không thấy cảm biến màu (I2C 0x10) ...` | Thiếu cảm biến màu | Kiểm dây mạch line |
| `không bật được đèn trắng của cảm biến line, màu đọc có thể sai` | | Kiểm dây mạch line |
| `không thấy cảm biến khoảng cách (đã thử D7/D8, D8/D7...), khối trả về 999` | Không thấy siêu âm | Cắm Trig D7, Echo D8 rồi khởi động lại robot |
| `ô màu cần gắn giá trị của khối "cảm biến màu" ...` | Ô của "đang thấy màu ( )" gắn số hay chữ khác | Gắn biến đã lưu từ khối "cảm biến màu" |
| `không thấy cảm biến góc, càng chạy theo thời gian ...` | Thiếu MPU6050, càng không tự dừng khi kẹp vật | Báo người phụ trách robot |
| `càng chạy hết 3.5 giây mà chưa thấy bị ghì` | Càng không tự dừng | Kiểm càng có bị kẹt hay trượt răng không |
| `không lưu được ... vào bộ nhớ` | Không ghi được `vbot_config.json` | Bỏ qua được; robot dò chân siêu âm lại ở lần chạy sau |

## 5. Chương trình mẫu để thử robot đầu buổi

Mỗi chương trình đặt dưới "khi Yolo UNO khởi động", sau khối khởi tạo.

1. **Di chuyển:** đi tới 30 cm tốc độ 50; quay phải 90 độ tốc độ 50; in "góc quay của robot"; đi lùi 30 cm. Đo bằng thước: robot đi được khoảng 30 cm, góc in ra gần 90.
2. **Dừng trước vật:** "di chuyển tới tốc độ 50"; "lặp lại cho đến khi cảm biến khoảng cách < 20 cm" (thân rỗng); "dừng". Robot dừng cách vật khoảng 20 cm.
3. **Càng:** mở càng; đóng càng; đóng càng lần nữa (siết một nhịp).
4. **Line và màu:** lặp lại mãi: in "cảm biến line đọc giá trị S3". Rê robot qua vạch đen: số đổi 0 và 1.

## 6. Giới hạn hiện tại

- Thư viện đang hoàn thiện. Mức chính xác cần đạt (đi 30 cm sai ±1 cm, quay 90° sai ±2°...) ở `decisions.md` Q18; số đã đo trên robot ở `completeness.md`.
- Càng, siêu âm, màu chưa chạy trên robot thật (22/12/2026).
- Màu đã học mất khi tắt robot.
