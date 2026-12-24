# Bước 2: càng kẹp và cảm biến (Python)

Càng kẹp (cổng M1 đến M4, mặc định M3), cảm biến line 5 mắt, siêu âm và cảm biến màu cho thư viện `visionbot-basic`. Thiết kế theo `docs/decisions.md`: Q5 (tự khởi tạo), Q8, Q9 (càng), Q10 (line), Q11 (siêu âm), Q12 (màu), Q14 (chờ và dừng), Q17 (bộ đo).

**Trạng thái (22/12/2026): line 5 mắt đã chạy trên robot; càng, siêu âm, màu chưa chạy.** Tối 21/12 robot chạy nhiều lượt dò line bằng khối trong app OhStem (code `main` dc94ab1): số thô trên sa bàn là nền khoảng 3.900, vạch đen 2.100 đến 2.600, nên ngưỡng 3.000 dùng được. Bộ đo bước 2 (`run_tests.py --step 2`) chưa chạy. Ngoài ra đã kiểm bằng `mpy-cross` 1.26 và mô phỏng CPython. Phần đo trên robot ở mục "Thử trên robot".

**24/12/2026: chọn cổng càng và đảo chiều càng (Q8). CHƯA chạy trên robot**, mới kiểm trên mô phỏng.

## File

| File | Nội dung |
|---|---|
| [`vbot.py`](../vbot.py) | Thêm `robot.gripper()`, các hàm đọc cảm biến, `robot.stop_now()`, hàm `stop_all()` và lớp bọc `run_loop()` cho nút dừng của app (mục "Nút dừng của app") |
| [`vbot_sensors.py`](../vbot_sensors.py) | Mới: lớp `Line5`, `Sonar`, `ColorSensor`, đọc ghi `vbot_config.json` |
| [`tests/fake_machine.py`](../tests/fake_machine.py) | Mới: giả module `machine`, `setting` (I2C line và màu, chân siêu âm, `time_pulse_us`) |
| [`tests/sim_sensors.py`](../tests/sim_sensors.py) | Mới: mô phỏng bước 2 (30 bài) |
| [`tests/sim_motion.py`](../tests/sim_motion.py) | Thêm mô hình càng (trục vít có độ rơ, mức rung đo 13/10) và gia tốc kế; các bài bước 1 vẫn đạt |
| [`tools/robot_bench.py`](../tools/robot_bench.py), [`tools/run_tests.py`](../tools/run_tests.py), [`tools/vbot_link.py`](../tools/vbot_link.py) | Thêm lệnh và phần đo bước 2 (`--step 2`); bản gộp nạp RAM có thêm `vbot_sensors.py` |

## API

```python
from vbot import *

robot.setup_gripper(M3)                # cổng động cơ càng: M1..M4 (hay 'M1'..'M4'); không gọi thì M3
await robot.gripper('open')            # 'open' | 'close'; chờ càng xong; True khi xong, False khi bị cắt
robot.line_match(0, 1, 1, 0, 0)        # S1..S5, 1 = thấy vạch: True khi 5 mắt đúng mẫu này
robot.line_read(3)                     # một mắt (1..5): 1 thấy vạch, 0 nền
robot.sonar_cm()                       # cm phía trước; 999 khi đo hỏng hay không có cảm biến
robot.sonar_cm() < 30                  # khối so sánh sinh ra đúng biểu thức này
robot.color()                          # (R, G, B) số thô, trung bình 4 lần đọc gần nhất
robot.is_color(mau_da_hoc)             # so với giá trị đã lưu từ robot.color()
robot.is_color('red')                  # 'red' | 'green' | 'blue', không cần học
```

| Lệnh | Khối dự kiến | Chờ xong | Trả về |
|---|---|---|---|
| `setup_gripper(port)` | khởi tạo càng ở cổng [M1/M2/M3/M4] (Q8, 24/12) | | |
| `gripper(action)` | [mở/đóng] càng (Q8) | có | `True` / `False` |
| `line_match(s1..s5)` | cảm biến line phát hiện S1 … S5 (Q10) | | đúng/sai |
| `line_read(i)` | cảm biến line đọc giá trị [S1…S5] | | 0 hoặc 1 |
| `sonar_cm()` | đọc cảm biến khoảng cách (cm) (Q11) | | số |
| `sonar_cm() < N` | cảm biến khoảng cách [< / >] N cm | | đúng/sai |
| `color()` | cảm biến màu (Q12) | | `(R, G, B)` |
| `is_color(x)` | đang thấy màu [giá trị] / đang thấy màu [đỏ/xanh lá/xanh dương] | | đúng/sai |

`robot.last_result` sau lệnh càng: `gripped` (tự dừng vì bị ghì), `nudge` (đã ở đúng trạng thái, siết một nhịp), `timeout` (hết 3,5 giây), `timed` (không có IMU, chạy theo thời gian), `cut`.

## Cách chạy bên trong

### Càng kẹp (Q8, Q9, Q14)

Cổng càng (`robot.grip_port`, mặc định M3):

- `setup_gripper()` không cần khối khởi tạo, không làm càng chạy, đứng trước hay sau `setup()` đều được (`setup()` không đổi cổng). Cổng sai thì `ValueError` `VisionBot: cổng càng phải là M1, M2, M3 hoặc M4`.
- Đổi sang cổng khác: lệnh càng đang chạy bị cắt (trả `False`), cổng cũ tắt, trạng thái mở/đóng thành "chưa biết". Gọi lại đúng cổng đang chọn thì không làm gì. Lệnh di chuyển đang chạy không bị cắt.
- Chạy lại chương trình mà robot không reset: cổng về M3 lúc `run_loop()` kết thúc (bấm Dừng, lỗi, hay chạy hết), sau khi đã tắt motor. Chương trình viết tay không dùng `run_loop()` thì cổng giữ tới lần gọi `setup_gripper()` sau hay tới khi reset.

Lệnh mở, đóng:

1. Tạo driver và IMU nếu chưa có, không cần khối khởi tạo; không tự hiệu chỉnh cảm biến góc (càng không cần). Mạch động cơ không trả lời thì thử lại khoảng 1 giây rồi dừng chương trình với `không thấy mạch động cơ` (24/12, `docs/step1-motion-core.md`).
2. Robot đang chạy (lệnh chạy mãi, `set_wheels`) thì lệnh càng thay lệnh đó: phanh hai bánh 150 ms, nhả, chờ encoder hai bánh đổi dưới 2 độ trong 100 ms (tối đa 1 giây).
3. Chạy động cơ càng ở 60%: **- mở, + đóng** (Thắng quan sát trên robot ngày 24/12; số đo 13/10 trong `rnd/README.md`, trên M4, là + mở và không còn đúng với robot đang test). Tắt bộ lọc 44 Hz của MPU6050 trong lúc đo vì ngưỡng 0,009 g đo ở chế độ không lọc (`main_ble.py` `kep()`), xong thì bật lại.
4. Bỏ qua 600 ms đầu, rồi đọc gia tốc kế liên tục (nhường task khác sau mỗi lần đọc), mỗi cửa sổ 100 ms tính độ lệch chuẩn của độ lớn gia tốc. Hai cửa sổ liên tiếp dưới 0,009 g thì tắt càng. Tối đa 3,5 giây thì tắt và in `VisionBot: càng chạy hết 3.5 giây mà chưa thấy bị ghì`.
5. Nhớ trạng thái (`robot.grip_state`). Gọi lại đúng trạng thái đang có thì chỉ chạy 300 ms theo chiều đó. Lệnh bị cắt thì trạng thái thành "chưa biết", lần sau chạy đủ.
6. `robot.stop()` hay lệnh di chuyển mới cắt lệnh càng: động cơ càng tắt ngay ở vòng đọc kế tiếp, lệnh trả `False`. Nút dừng của app tắt càng ngay lúc Ctrl-C (mục "Nút dừng của app").
7. Càng ở M3, M4: tắt bằng hai chân ESP32 trước (không qua I2C), rồi mới ghi thanh ghi driver, nên I2C hỏng vẫn tắt được. Càng ở M1, M2: chỉ tắt được qua I2C, ghi lỗi thì thử lại (tối đa 3 lần); vẫn lỗi thì in `VisionBot: không tắt được động cơ càng vì mất kết nối với mạch động cơ: tắt nguồn robot`. Hai lệnh càng chồng nhau (gọi từ hai task) thì lệnh sau giữ động cơ; lệnh trước kết thúc không tắt lệnh sau (sau review 21/12).

Trong lúc càng chạy, thư viện không cộng góc từ gyro (robot đứng yên; rung của càng làm góc trôi), nên `robot.angle()` giữ nguyên.

### Line 5 mắt (Q10)

Đọc 5 số analog (thanh ghi 0x10 của mạch STM32 ở 0x24), mắt nào dưới 3.000 thì là thấy vạch. Không dùng byte 0/1 của firmware vì ngày 14/10 R&D thấy nó bật không đều (ngưỡng trong firmware chưa hiệu chỉnh, `rnd/README.md`). Số đo 14/10: nền 3.749 đến 3.954, băng dính đen 1.411 đến 2.500.

Thiếu mạch line (hay lỗi I2C): `line_read()` trả 0, `line_match()` trả `False`, in một lần `VisionBot: không thấy cảm biến line 5 mắt (I2C 0x24) ...`; cứ 2 giây thử nối lại một lần, nên cắm lại thì chạy tiếp.

### Siêu âm (Q11)

Lần đọc đầu thì dò chân, theo thứ tự: cặp đã lưu trong `vbot_config.json`, D7/D8 (Trig/Echo), D8/D7, rồi quét các chân trống. Một cặp được nhận khi hai lần phát xung Trig 10 µs đều có xung Echo (dài 100 µs trở lên, hoặc kéo quá 25 ms khi không có vật). Khi quét, thư viện phát xung trên từng chân Trig ứng viên rồi theo dõi cùng lúc mọi chân còn lại trong 8 ms, chân nào lên mức cao thì thử lại cặp đó như trên.

- Chân quét: D5, D6, D9 đến D13, A0 đến A2 (cùng D7, D8).
- Bỏ qua: I2C (SCL, SDA = A5, A4), UART camera D3/D4, BOOT, LED RGB, D0/D1 (PSRAM) như Q11, và thêm chân của M3 (D2, A3) và M4 (A7, A6). Lí do thêm: `vbot_mdv2.py` điều khiển M3, M4 bằng chính các chân đó, phát xung Trig lên đó sẽ làm giật càng.
- Tìm được thì ghi `{"sonar": [trig, echo]}` vào `vbot_config.json` ở gốc flash (chỉ ghi khi khác số đã lưu).
- Không thấy cảm biến: trả 999, in một lần `VisionBot: không thấy cảm biến khoảng cách ...`; không dò lại tới khi khởi động lại.
- Quét các chân trống chỉ chạy một lần: không thấy thì ghi `{"sonar": []}`, các lần chạy sau chỉ thử D7/D8 và D8/D7 (khoảng 0,1 giây). Lí do (sau review 21/12): lượt quét kéo từng chân trống xuống thấp vài µs rồi để thành input, nên servo hay LED cắm ở các chân đó sẽ tắt. Muốn quét lại thì chạy bench `sonar probe`. Chân Trig ứng viên trả về input ngay sau xung.

Mỗi lần đọc phát một xung, `cm = µs / 58`, nhận 2 đến 400 cm, ngoài khoảng đó trả 999. Hai lần phát xung cách nhau ít nhất 50 ms để tiếng vọng cũ tắt; gọi lại sớm hơn thì trả ngay số cũ, không chờ. Một lần đọc chỉ chặn trong lúc chờ tiếng vọng: khoảng 1 ms ở 12 cm, tối đa 25 ms khi không có vật. Lần đọc đầu chặn lâu hơn vì dò chân (đo trên mô phỏng): khoảng 55 ms khi cảm biến ở D7/D8, khoảng 0,3 giây khi phải quét, khoảng 0,25 giây khi không có cảm biến (lần sau 0,1 giây). Trong lúc chặn, bánh giữ mức điện cuối, vòng điều khiển chạy tiếp ngay sau đó.

### Màu (Q12)

Cảm biến màu VEML6040 (0x10) nằm trên mạch line 5 mắt. Lần đọc đầu: cấu hình (thời gian tích phân 40 ms), bật đèn trắng của mạch line (thanh ghi 0x1A), chờ 85 ms (hai chu kì tích phân), đọc 1 mẫu, rồi chạy một task nền đọc R, G, B mỗi 45 ms. Lần đọc đầu chặn khoảng 90 ms. Task nền ngừng hơn 0,5 giây (chương trình chạy lại không reset) thì lần đọc sau tạo task mới. `color()` trả trung bình 4 mẫu gần nhất (khoảng 180 ms), nên không chặn vòng điều khiển khi robot đang chạy.

- **So với màu đã học** (`is_color(giá trị)`): khớp khi khoảng cách tỉ lệ màu (r, g, b chia cho R+G+B) không quá 0,03 và độ sáng (R+G+B) chênh không quá 0,35 theo log (khoảng ±40%). Có độ sáng nên phân biệt được vạch đen với nền trắng (cùng màu xám).
- **Màu có sẵn** (`is_color('red' | 'green' | 'blue')`): lấy màu tham chiếu gần nhất trong bảng tỉ lệ Thuận đo trên loại cảm biến này (`veml6040.py` `_COLOR_REFS`): đỏ, xanh lá, xanh dương, vàng, hồng thẫm, trắng. Chỉ đúng khi màu gần nhất là màu được hỏi; quá tối (R+G+B dưới 1.500) thì sai với cả ba.
- Thiếu cảm biến: `color()` trả `(0, 0, 0)`, `is_color()` trả `False`, in nhắc một lần. Giá trị gắn vào ô không phải màu (ví dụ số 5) hay tên màu khác: `False`, in nhắc một lần.

### Nút dừng của app (sửa sau sự cố 22/12/2026)

**Sự cố.** 22/12 09:51, `lf_map.py` (PR #9) chạy bằng nút Chạy của app OhStem qua BLE. Bấm Dừng: robot không dừng, tăng tốc thêm khoảng 40 cm ra sàn tới khi chạm thùng giấy. Motor chỉ tắt khi chạy một chương trình mới gọi `await robot.stop()`. Log terminal của app (`results/video/1222_095104_lfmap_d1_eye15.mp4.log` của repo vision-bot):

```
App stopped
>
MicroPython v1.22.2 on 2024-03-06; Yolo UNO with ESP32S3
>>>
>>> exec('try: stop_all()\nexcept: pass')
>>>
MicroPython v1.22.2 ...
```

**App làm gì khi bấm Dừng** (`rnd/notes/giao-thuc-ohstem-app.md` mục 3c, log trên):

1. Gửi Ctrl-C (`0x03`). Chương trình đang ở raw REPL (nút Chạy nạp bằng raw REPL). `run_loop()` của firmware bắt `KeyboardInterrupt`, in `App stopped`, raw REPL in `>`. Từ đây không còn dòng code nào của chương trình chạy nữa. App còn gửi lại `0x03` sau 100 ms và 500 ms nếu chưa thấy `>>> `.
2. Robot in lời chào `MicroPython v1.22.2 ...` rồi app chạy `exec('try: stop_all()\nexcept: pass')` ở REPL thường. Lỗi nào trong `stop_all()` cũng bị `except: pass` nuốt.
3. Lần chạy 22/12, `stop_all()` chạy lúc đó là bản rỗng của `boot.py` firmware (`def stop_all(): pass`), không phải bản của `vbot`. Điều phối đọc lời chào ở bước 2 là app soft reboot trước khi gọi `stop_all()`. Lời chào này cũng là chữ MicroPython in khi rời raw REPL (Ctrl-B), và log không có dòng `MPY: soft reboot`. Chưa chắc là cách nào, nhưng kết quả trên robot là như nhau: không có `stop_all()` nào của `vbot` tắt được bánh. Driver MDV2 giữ lệnh bánh cuối cùng; M3, M4 giữ PWM trên chân ESP32.

**Các hướng đã xét:**

| Hướng | Kết luận |
|---|---|
| `stop_all()` trong `vbot` (như Rover) | Không đủ, đã hỏng trên robot (bước 3) |
| `yolo_uno.deinit = ...` (cách `visionbot_espcam` dùng, khối OhStem sinh `def deinit()`) | Mã nguồn `run_loop` của Yolo UNO đóng băng trong firmware, không có trong repo AITT-VN công khai, nên không biết chắc `deinit()` có được gọi khi Ctrl-C không. Chương trình có khối khác (nút BOOT...) còn ghi đè `yolo_uno.deinit` |
| Watchdog phía MDV2 | Không có: driver chỉ có thanh ghi encoder, tốc độ, phanh, đảo chiều, servo, phiên bản, pin (`vbot_mdv2.py`, `visionbot_espcam/mdv2_rev_f.py`). Không có thanh ghi timeout hay heartbeat |
| Ngắt motor khi I2C im N ms | Cần code chạy sau khi chương trình đã dừng; phía ESP32 không còn gì chạy, phía MDV2 không có (hàng trên) |
| `sys.atexit` | Chỉ có ở vài port và chạy khi MicroPython thoát hẳn, không chạy khi Ctrl-C một chương trình ở raw REPL |
| Sửa `boot.py` của robot | Ngoài thư viện, mỗi robot phải sửa tay, "Cập nhật firmware" ghi đè |
| **Bọc `run_loop()` (đã chọn)** | Ctrl-C bao giờ cũng làm `run_loop()` kết thúc (bắt lỗi hay không), và lúc đó vẫn còn chạy được Python. Không phụ thuộc app gọi `stop_all()` nào, có soft reboot hay không |

**Cách làm** (`vbot.py`, cuối file):

- Lúc import, `vbot` thay `yolo_uno.run_loop` bằng `vbot.run_loop`: gọi `run_loop` gốc trong `try`, `finally` thì tắt motor. Chương trình khối và chương trình viết tay đều `from vbot import *` rồi `from yolo_uno import *` (lấy bản đã bọc), và `vbot` cũng xuất `run_loop` đã bọc nên import theo thứ tự ngược lại vẫn được. Import lại (bản gộp RAM chạy hai lần) không bọc hai lần (`yolo_uno._vbot_run_loop` giữ bản gốc).
- Tắt motor (`_halt_motors`): tắt Ctrl-C (`micropython.kbd_intr(-1)`) để lần `0x03` thứ hai của app không cắt ngang, `robot.stop_now()` (tắt cổng càng đang chọn, với M3, M4 là hai chân ESP32 trước, rồi E1, E2, cắt mọi lệnh), phanh E1 E2 150 ms rồi nhả như `robot.stop()`, đưa cổng càng về M3, bật lại Ctrl-C. Ngắt lọt vào trước khi `kbd_intr(-1)` có tác dụng thì làm lại (tối đa 3 lần).
- Chương trình kết thúc vì lỗi hay chạy hết cũng tắt motor theo đường này.
- Giữ `stop_all()`: khi app gọi được bản của `vbot` thì nó tắt lại lần nữa, vô hại.
- Không che: chương trình viết tay không dùng `run_loop()` (ví dụ `asyncio.run(main())`). Mọi chương trình của app và các ví dụ đều dùng `run_loop()`.

**Kiểm không cần robot** (`nice -n 10 python3 tests/sim_app_stop.py`, có trong `tests/run_all.sh`): giả `yolo_uno` của firmware (`run_loop` bắt `KeyboardInterrupt`, in `App stopped`) trước khi import `vbot`, chạy chương trình dạng của app, gửi Ctrl-C ở giờ ảo, rồi chạy `stop_all()` rỗng của `boot.py` như app:

| Bài | Kiểm |
|---|---|
| `t_reproduce_incident` | Không có lớp bọc: bánh giữ lệnh cuối, chạy thêm khoảng 13 cm trong 1 s (giống sự cố) |
| `t_stop_wheels`, `t_stop_wheels_yolo_import_first` | `set_wheels(20, 20)`, Ctrl-C sau 1 s: bánh tắt, robot đi thêm 0,14 cm từ lúc Ctrl-C; Ctrl-C bị tắt trong lúc dừng; hai thứ tự import |
| `t_stop_gripper` | Ctrl-C khi càng đang mở: M3 tắt, càng đứng yên |
| `t_stop_gripper_each_port` | Như trên với càng ở M1, M2, M3, M4: tắt đúng cổng, cổng về M3 |
| `t_next_program_uses_m3` | Chương trình có khối khởi tạo càng (M1, trước hay sau khởi tạo robot), rồi chạy chương trình không có khối trên cùng đối tượng `robot`: càng ở M3 |
| `t_stop_gripper_half_way_forgets_state` | Càng đang đóng, Dừng khi mở dở, chạy lại "đóng": đóng hẳn, không chỉ siết một nhịp |
| `t_stop_firmware_lets_interrupt_through` | `run_loop` gốc không bắt Ctrl-C: vẫn tắt, `KeyboardInterrupt` vẫn ra ngoài |
| `t_second_ctrl_c_during_stop` | Ctrl-C thứ hai lọt vào lúc dừng: dừng lại lần nữa |
| `t_stop_before_setup`, `t_program_end_stops_motors`, `t_stop_all_still_works`, `t_guard_installed` | Dừng lúc đang khởi tạo; chương trình lỗi giữa chừng; `stop_all()` của `vbot`; bọc đúng một lần |

**Kiểm trên robot:** `docs/step3-blocks.md`, mục "Việc cần làm", ý 7.

## Câu kĩ thuật tự chốt

| Câu | Chốt | Lí do |
|---|---|---|
| Tách module | Càng nằm trong `vbot.py` (dùng chung số thế hệ lệnh để `stop()` cắt được, dùng driver và IMU sẵn có); line, siêu âm, màu ở `vbot_sensors.py`, gọi qua `robot.*` | Khối sinh mã chỉ cần `from vbot import *` và một đối tượng `robot`; tên không đụng biến của HS |
| Tên hàm | `gripper`, `line_match`, `line_read`, `sonar_cm`, `color`, `is_color`; tham số chuỗi `'open'`, `'close'`, `'red'`, `'green'`, `'blue'` | Cùng cách đặt tên bước 1 |
| Bỏ qua 600 ms đầu khi đo rung càng | Có (`grip_skip_ms`) | `cang_tu_dung.py` không bỏ, nhưng bản sau của R&D (`main_ble.py` `kep()`, 14/10) bỏ 600 ms vì độ rơ trục vít khi đổi chiều. Tổng vẫn tối đa 3,5 giây |
| Càng khi không có IMU | Chạy theo thời gian: mở 2,1 giây, đóng 2,4 giây, in nhắc một lần | Số đo chu kỳ định thời trong `rnd/README.md` (mở 2,2, đóng 2,3, khuyên giảm mở còn 2,1) |
| Siết một nhịp | 300 ms ở 60%, không đo rung | Đủ để nhích trục vít khi đã kẹp; ngắn hơn 600 ms nên đo rung không có nghĩa |
| Trị "đọc giá trị S1…S5" | 0 hoặc 1 (thấy vạch), không phải số analog | Như khối `rover_line_sensor_read_single`; Q10 bỏ khối analog |
| Ngưỡng line | 3.000, một ngưỡng cho cả 5 mắt | Số 14/10 (`main_ble.py` `NGUONG = 3000`); bench bước 2 đo lại trên sa bàn |
| Lưu cặp chân siêu âm | `vbot_config.json` ở gốc flash, khoá `sonar` | Rover lưu tỉ lệ tốc độ vào `config.json` theo cách này; tên riêng để không đè file của Rover. Các tham số khác (bước 1) để sau |
| Giá trị màu | Bộ ba số thô `(R, G, B)` | HS lưu vào biến rồi so; in ra thấy ba số. Không đổi sang 0–255 vì chưa có mức trắng chuẩn |
| Ngưỡng so màu | Tỉ lệ màu 0,03; độ sáng 0,35 (log) | Tham chiếu xanh lá và trắng của Thuận cách nhau 0,048, nên ngưỡng phải dưới mức đó; bench bước 2 kiểm 5 màu học rồi so chéo |
| Màu có sẵn | Màu gần nhất trong 6 tham chiếu của Thuận; bỏ "xanh lơ" | Xanh lơ và xanh dương trên cảm biến này chỉ cách 0,008 (ghi chú trong `veml6040.py`); giữ vàng, hồng thẫm, trắng để giấy vàng hay nền trắng không bị nhận là xanh lá |
| Cổng càng về mặc định | Đặt lại M3 khi `run_loop()` kết thúc (24/12) | App chạy lại chương trình có thể không reset, `robot` còn nguyên trong RAM. Đặt lại lúc bắt đầu `run_loop()` sẽ xoá lựa chọn gọi trước `run_loop()`; đặt lại trong `setup()` sẽ xoá khối đứng trước khối khởi tạo robot |
| Nút dừng của app | Bọc `yolo_uno.run_loop()`: Ctrl-C làm `run_loop` kết thúc thì tắt càng, phanh E1 E2 150 ms rồi nhả. Giữ cả `stop_all()` | `stop_all()` như Rover không đủ: robot 22/12 không dừng (mục "Nút dừng của app") |

## Lệch so với `docs/decisions.md`

- **Q11, quét chân chỉ một lần (sau review 21/12):** quét các chân trống chỉ chạy ở lần đầu không thấy cảm biến; sau đó ghi `[]` và chỉ thử D7/D8, D8/D7. Lí do ở mục Siêu âm. Cắm siêu âm vào chân khác sau lần đó thì chạy bench `sonar probe` để quét lại.
- **Q11, chân bỏ qua khi dò:** thêm D2, A3, A6, A7 (chân của M3, M4) vào danh sách bỏ qua. Lí do ở mục Siêu âm. Nếu siêu âm cắm vào các chân đó thì sẽ không tìm thấy.
- **Q8, đo rung:** thêm 600 ms bỏ qua ở đầu (xem bảng tự chốt). Ngưỡng, số cửa sổ và giới hạn 3,5 giây giữ như Q8.
- **Q8, không có IMU:** thêm nhánh chạy theo thời gian; Q8 không nói tới trường hợp này.
- **Q8, cổng và chiều càng (24/12):** thêm khối chọn cổng (mặc định M3), mở là duty âm. Ghi ở Q8 trong `docs/decisions.md`.
- Không đổi tên hay ô nhập của các khối đã có; 24/12 thêm một khối (chọn cổng càng) và hai khối kiểm tra phần cứng, tổng 21.

## Kiểm khi chưa có robot (21/12/2026)

**`mpy-cross` 1.26.1:** `vbot.py` (49,5 KB), `vbot_sensors.py` (17,6 KB), `vbot_mdv2.py`, `vbot_imu.py`, `tools/robot_bench.py` và bản gộp 71,7 KB (bước 1 là 48,5 KB) đều dịch được.

**Mô phỏng bước 2** (`nice -n 10 python3 tests/sim_sensors.py`): mô hình càng trục vít (độ rơ 0,45 giây khi đổi chiều, hành trình 1,6 giây ở 60%, rung 0,02 đến 0,03 g khi chạy, 0,006 g khi ghì, như số đo 13/10); line, màu, siêu âm giả trên `machine` giả. **22/22 bài đạt** (thêm sau review 21/12: `t_grip_overlap` hai lệnh càng chồng nhau, lệnh sau giữ động cơ càng và đóng hẳn; `t_grip_off_without_i2c` mất I2C khi càng chạy vẫn tắt được càng ở M3):

| Bài | Kiểm | Kết quả trên mô hình |
|---|---|---|
| `t_grip_open_close` | mở rồi đóng, tự dừng, bộ lọc bật lại | mở 2.302 ms, đóng 2.302 ms, rung khi chạy 0,017 đến 0,027 g |
| `t_grip_holds_object` | kẹp vật giữa chừng; gọi "đóng" lần nữa | dừng ở vật sau 1.702 ms; siết 301 ms |
| `t_grip_stops_wheels_first` | gọi càng khi đang `move()` | bánh đứng yên (0 độ/giây) trước khi càng chạy; task chạy mãi không chạy lại |
| `t_grip_timeout` | càng không bao giờ bị ghì | tắt ở 3.501 ms, in lí do |
| `t_grip_cut_by_stop` | `stop()` khi đang chạy (đã và chưa khởi tạo), `stop_all()` | càng tắt ngay, lệnh trả `False`, trạng thái thành chưa biết |
| `t_grip_no_imu` | không có MPU6050 | mở 2.100 ms, đóng 2.401 ms theo thời gian, nhắc một lần |
| `t_grip_low_battery` | pin 75% | vẫn tự dừng, mở 2.801 ms |
| `t_line_read_match`, `t_line_missing` | đọc từng mắt, so mẫu; thiếu mạch, cắm lại, lỗi I2C | đạt, nhắc một lần |
| `t_sonar_d7d8` | cảm biến ở D7/D8 | dò 55 ms, chỉ chạm chân D7, lưu `[10, 17]`; đọc sau đó chặn 1,2 ms, gọi lại trong 50 ms trả ngay số cũ |
| `t_sonar_reversed_plug` | cắm ngược D8/D7 | tìm thấy ở cặp thứ hai |
| `t_sonar_other_pins` | cắm D9/D10 | quét 489 ms; lần khởi động sau thử cặp đã lưu trước, không quét |
| `t_sonar_missing` | không có cảm biến | lần đầu 247 ms, lưu `[]`; lần khởi động sau 100 ms, chỉ thử D7/D8; trả 999, nhắc một lần, không chạm chân bị loại |
| `t_sonar_range` | 10, 50, 300 cm, không vọng, 1 cm | đúng số; 999 khi ngoài 2 đến 400 cm |
| `t_color_led_and_read` | đèn trắng tự bật, trung bình, task nền cập nhật | sai dưới 3% |
| `t_color_learn_and_match` | học đỏ, xanh lá, xanh dương, nền, vạch rồi so chéo | mỗi màu chỉ khớp chính nó; tối 20% vẫn khớp, tối 60% thì không |
| `t_color_builtin` | màu có sẵn với 6 mặt màu và vạch đen | chỉ đúng màu được hỏi; vàng, hồng, trắng, đen sai với cả ba |
| `t_color_missing` | không có cảm biến màu | `(0, 0, 0)`, sai, nhắc một lần |
| `t_sensors_while_driving` | đọc 3 cảm biến mỗi 20 ms trong lúc đi 30 cm | đi 30,11 cm |

Mô hình chỉ kiểm logic. Ngưỡng rung, ngưỡng line, ngưỡng so màu và các tham chiếu màu phải đo trên robot.

**24/12 (cổng và chiều càng), `sim_sensors.py` 30/30:**

| Bài | Kiểm |
|---|---|
| `t_grip_default_m3` | không có khối khởi tạo càng: chỉ M3 chạy, mở duty -60, đóng +60 |
| `t_grip_each_port` | M1 đến M4 (số hay chuỗi), trước và sau `setup()`: chỉ cổng đã chọn chạy, `setup_gripper()` không chạm phần cứng |
| `t_grip_stop_each_port` | `stop()`, `stop_all()`, lệnh di chuyển mới tắt đúng cổng |
| `t_grip_change_port_while_running`, `t_grip_change_port_and_wheels` | đổi cổng khi càng đang chạy hay đang phanh bánh; không cắt lệnh di chuyển |
| `t_grip_bad_port` | cổng sai thì `ValueError` |
| `t_grip_m1_m2_off_retries` | ghi I2C lỗi khi tắt M1, M2 thì thử lại; lỗi hẳn thì in cảnh báo |
| `t_driver_m3_m4_reverse` | `vbot_mdv2.py` thật trên chân giả: M3, M4 đảo chiều và tắt đúng chân |

**Bộ đo trên mô phỏng** (`nice -n 10 python3 tests/sim_bench.py`): sau phần bước 1 (31 dòng như cũ), chạy `run_tests.py --step 2` với người đo giả: 25 dòng CSV, đúng số phép đo; siêu âm cắm ngược vẫn dò ra `17/10`; không dòng nào "KHÔNG ĐẠT".

**Bước 1 vẫn đạt:** `tests/sim_motion.py` 22/22.

## Thử trên robot

Chuẩn bị như bước 1 (`docs/step1-motion-core.md`, mục "Thử trên robot"). Thêm:

- Một vật phẳng để đo siêu âm (hộp giấy, quyển sách dựng đứng), thước 60 cm.
- Giấy đỏ, xanh lá, xanh dương, một chỗ nền sa bàn và một đoạn vạch đen.
- Một vật nhỏ để kẹp (hộp giấy, khối gỗ).

### Lệnh

```bash
python tools/run_tests.py --step 2                   # đủ 4 phần: grip, sonar, color, line
python tools/run_tests.py --step 2 --only grip       # chỉ một phần
python tools/run_tests.py --step 2 --only grip --grip-port M4   # càng cắm cổng khác M3
python tools/run_tests.py --step 2 --battery low --only grip   # càng lúc pin yếu
python tools/vbot_link.py cmd "grip open" "sonar read 5" "line led 1" "color check" "set grip_vib 0.008"
```

Robot chạy bản gộp trong RAM như bước 1, không ghi `main.py`. Riêng siêu âm có ghi một file nhỏ `vbot_config.json` vào flash (cặp chân tìm được).

### Cách đo

| Phần | Phép đo (Q17) | Thắng làm | Nhập |
|---|---|---|---|
| `grip` | mở, đóng, mở, mở lần nữa (siết), đóng, đóng lần nữa (siết), rồi kẹp vật | Robot đứng yên, không chạm tay vào robot khi càng chạy | Enter nếu càng mở hết, khép hết, siết nhẹ đúng; ghi chú nếu không |
| `sonar` | dò chân từ đầu, rồi đo vật cách 10, 30, 50 cm (5 lần mỗi khoảng) | Đặt vật phẳng vuông góc, đo từ mặt cảm biến | khoảng cách thật (Enter nếu đúng số script nói) |
| `color` | học đỏ, xanh lá, xanh dương, nền, vạch; rồi đặt lại từng màu để robot so | Cảm biến màu nằm giữa mảnh màu; lần kiểm đặt lệch chỗ cũ một chút | không nhập số |
| `line` | 5 mắt trên nền, 5 mắt trên vạch, mỗi chỗ đọc khi đèn trắng tắt và bật | Đặt robot ngang vạch để cả 5 mắt nằm trên vạch | ghi chú loại sàn, vạch nếu cần |

CSV: `results/q17s2_<ngày>_<giờ>_<full|low>.csv`, cùng cột với bước 1, thêm cột `robot` (tên BLE) và `data` (số robot trả: rung từng phần, chân siêu âm, R/G/B và tỉ lệ màu, số analog từng mắt). Cột `q18_pass` ở bước 2 là kiểm hành vi (tự dừng đúng, khớp đúng màu, đúng 5 mắt), không phải mức Q18 vì Q18 chưa đặt mức cho cảm biến.

### Cần xem trong kết quả

- **Chiều càng (24/12):** bước "mở" càng phải mở ra, "đóng" phải khép lại, ở cổng đang cắm. Thử riêng M1 hay M2 nếu lớp có cắm càng ở đó, vì chưa đo M1, M2 quay cùng chiều với M3, M4.
- **Càng:** `vib_run_min` (rung thấp nhất khi càng đang chạy) phải cao hơn hẳn 0,009 g, `vib_end` (hai cửa sổ cuối) phải dưới 0,009 g. Nếu `vib_run_min` sát ngưỡng thì càng sẽ dừng giữa chừng: chỉnh bằng `set grip_vib <g>` rồi chạy lại. Q17 cần đo trên ít nhất 2 robot, mỗi robot cả pin đầy và pin yếu.
- **Siêu âm:** robot có dò ra `10/17` không (D7/D8 theo R&D). Sai số ở 10, 30, 50 cm.
- **Màu:** các dòng `color_check_*` có khớp đúng một màu không; dòng `color_learn_*` cho số để chỉnh ngưỡng (`set chroma_tol`, `set bright_tol`) và để thay bảng màu có sẵn bằng số đo trên sa bàn.
- **Line:** số analog trên nền và trên vạch so với ngưỡng 3.000, và đèn trắng bật có làm đổi số không (nếu có, ngưỡng phải tính lúc đèn bật vì khối màu bật đèn).

## Còn mở

- Ngưỡng rung 0,009 g mới đo trên một robot (Q8).
- Bảng màu có sẵn là số của Thuận, chưa đo với đèn trắng và giấy của sa bàn KDI.
- Bản gộp nạp RAM tăng lên 71,7 KB. Ngày 21/12 robot đã nạp được bản gộp (có `vbot_sensors.py`) qua BLE và USB-C; nếu sau này robot báo `MemoryError` thì tách bench bước 2 thành bản gộp riêng không có phần đo bước 1.
- Đèn trắng của mạch line có thể làm đổi số đọc của mắt line: chưa biết, bench đo cả hai trạng thái.
