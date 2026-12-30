# Bước 3: khối Blockly cho app.ohstem.vn

Extension OhStem của thư viện `visionbot-basic`: một nhóm khối VISION BOT gồm 22 khối trong toolbox (30/12: tốc độ đặt riêng bằng khối "đặt tốc độ", Q20), sinh Python gọi `vbot.py` (bước 1 và 2). Thiết kế theo `docs/decisions.md`: Q4, Q5 (khởi tạo), Q6, Q7 (di chuyển, khối đọc số), Q8 đến Q12 (càng, line, siêu âm, màu), Q13 (toolbox), Q14 (chờ và dừng), Q15 (thang tốc độ).

**Trạng thái (22/12/2026): đã cài vào app từ `main`, đã chạy một phần trên robot.** Tối 21/12 app OhStem cài extension ở `main` dc94ab1 (nhật kí không ghi cài bằng link hay zip), nạp 4 file Python qua BLE (khoảng 5 phút), chạy các chương trình dò line dùng khối khởi tạo, đi N cm, quay N độ, chạy mãi, bánh trái/phải, dừng, line so mẫu và đọc một mắt. Chưa chạy bằng khối: đi N giây, càng, siêu âm, màu, sự kiện nút BOOT. Ngoài ra đã kiểm bằng Blockly chạy trên Node (bản 9 và 12), `mpy-cross` 1.26 và mô phỏng CPython. Bảng chi tiết: `docs/completeness.md`. Khối chọn cổng càng và chiều càng đã đảo (24/12), khối càng chạy theo giây (29/12) CHƯA chạy trên robot. Bộ khối, chữ và icon 30/12 (Q20) CHƯA cài thử bằng link hay zip trong app và CHƯA chạy trên robot: chỉ mới nạp `definition.js` vào trang app để chụp ảnh khối, kiểm bằng Blockly trên Node và mô phỏng. Các mục "Thử trong app" bên dưới là của bản khối cũ.

## File

| File | Nội dung |
|---|---|
| [`config.json`](../config.json) | Khai báo extension: tên "VISION BOT", file Python (`vbot.py`, `vbot_sensors.py`, `vbot_mdv2.py`, `vbot_imu.py`), khối, toolbox, ngôn ngữ, poster |
| [`definition.js`](../definition.js) | 22 khối, 4 khối cũ và bộ sinh Python; bảng icon nhúng sẵn |
| [`toolbox.xml`](../toolbox.xml) | Nhóm VISION BOT, 6 nhãn mục, giá trị mẫu |
| [`languages/vi.js`](../languages/vi.js), [`languages/en.js`](../languages/en.js) | Câu khối và tooltip |
| [`images/`](../images) | Icon SVG: `robot`, `gauge`, `wheel`, `motor`, `stop`, `ruler`, `angle`, `gripper`, `track`, `sonar`, `palette`; ô chọn: mũi tên `a_up`, `a_dn`, `a_cw`, `a_ccw`, mắt line `line_on`, `line_off` |
| [`poster.png`](../poster.png), [`brand/`](../brand) | Ảnh trong danh sách extension và logo (`logo.svg`, `logo-128.png`, nguồn `poster.svg`; kiểu blueprint, Antigravity Gemini Neon vẽ theo bản Onshape "visonbot Mẫu 1" càng mới; cách xuất lại PNG ở `brand/README.md`) |
| [`tools/build_icons.py`](../tools/build_icons.py) | Chép `images/*.svg` vào bảng icon của `definition.js` |
| [`tests/blocks_test.js`](../tests/blocks_test.js) | Kiểm khối bằng gói npm `blockly`, sinh Python từ chương trình mẫu dùng đủ 26 khối (cả 4 khối cũ) |
| [`tests/sim_blocks.py`](../tests/sim_blocks.py) | Chạy Python sinh ra trên mô phỏng |

## Khối

Nhóm **VISION BOT** màu `#0f7b6c`. Mọi khối có icon ở đầu câu (mỗi loại lệnh một icon) và tooltip một dòng.

| Mục | Khối (tiếng Việt) | Icon | Giá trị mẫu | Python sinh ra |
|---|---|---|---|---|
| | khởi tạo Vision Bot bánh trái [E1] bánh phải [E2] | robot | | `await robot.setup(E1, E2)` |
| Di chuyển | đặt tốc độ (50) | đồng hồ tốc độ | 50 | `robot.set_speed(50)` |
| | di chuyển [↑/↓] (30) cm | bánh xe | 30 | `await robot.move_distance('forward', 30)` |
| | quay [↻/↺] (90) độ | bánh xe | ↻, 90 | `await robot.turn_angle('right', 90)` |
| | di chuyển [↑/↓/↺/↻] trong (2) giây | bánh xe | 2 | `await robot.move_time('forward', 2)` |
| | bắt đầu di chuyển [↑/↓/↺/↻] | bánh xe | | `await robot.move('forward')` |
| | quay bánh trái (50) bánh phải (50) | động cơ | 50, 50 | `await robot.set_wheels(50, 50)` |
| | dừng | biển dừng | | `await robot.stop()` |
| | quãng đường đã đi (cm) | thước | | `robot.distance()` |
| | góc đã quay (độ) | góc | | `robot.angle()` |
| | đặt lại quãng đường và góc về 0 | thước | | `robot.reset_distance_angle()` |
| Càng kẹp | khởi tạo càng ở cổng [M1/M2/M3/M4] | càng | M3 | `robot.setup_gripper(M3)` |
| | [mở/đóng] càng trong (2) giây | càng | 2 | `await robot.gripper('open', 2)` |
| Line 5 mắt | thấy vạch [○/●] × 5 (S1 đến S5) | vạch | ○○●○○ | `robot.line_match(0, 0, 1, 0, 0)` |
| | mắt [S1…S5] thấy vạch | vạch | S3 | `robot.line_read(3)` |
| Siêu âm | khoảng cách phía trước (cm) | cảm biến siêu âm | | `robot.sonar_cm()` |
| | vật phía trước [gần hơn/xa hơn] (30) cm | cảm biến siêu âm | 30 | `robot.sonar_cm() < 30` |
| Màu | màu đang thấy | bảng pha màu | | `robot.color()` |
| | đang thấy màu giống ( ) | bảng pha màu | | `robot.is_color(mau)` |
| | đang thấy màu [đỏ/xanh lá/xanh dương] | bảng pha màu | | `robot.is_color('red')` |
| Kiểm tra robot | quay bánh [trái/phải/cả hai] [tới/lùi] (10) vòng tốc độ (30) | robot | 10, 30 | `await robot.turn_wheel('left', 'forward', 10, 30)` |
| | điện áp pin (V) | robot | | `robot.battery()` |

↑ tới, ↓ lùi, ↻ quay phải, ↺ quay trái. "mắt [S3] thấy vạch" trả 1 hay 0, cắm được cả vào "nếu" và vào ô số.

**Bốn khối cũ có ô tốc độ** (`vbot_move_distance`, `vbot_turn_angle`, `vbot_move_time`, `vbot_move`) không còn trong toolbox từ 30/12, nhưng định nghĩa và bộ sinh Python giữ nguyên: chương trình đã lưu vẫn mở và chạy như trước. Tốc độ ghi trong khối cũ thắng tốc độ của khối "đặt tốc độ".

"đặt tốc độ" có hiệu lực từ lệnh di chuyển kế tiếp (đi N cm, quay N độ, đi N giây, bắt đầu di chuyển), không đổi lệnh đang chạy. Khối hai bánh và khối quay bánh theo vòng giữ tốc độ riêng.

Khối có điểm kết thúc và khối chạy mãi sinh `await`, nên chạy được trong các khối sự kiện của OhStem (Q14). Mọi khối thêm một dòng `from vbot import *` ở đầu chương trình.

## Câu kĩ thuật tự chốt

| Câu | Chốt | Lí do |
|---|---|---|
| Tên khối, tên chữ | Tiền tố `vbot_`, khoá chữ `VBOT_*` | Không trùng `visionbot_*` và `ROBOTICS_*` của Thuận, `rover_*`, nên cài chung được |
| Icon | SVG riêng trong `images/`, nhúng vào `definition.js` dạng data URI | Rover lấy icon từ S3 của OhStem; extension này chưa có chỗ lưu ảnh, link GitHub thì chỉ đúng sau khi merge vào `main`. Data URI hiện được ở mọi nhánh |
| Hướng trong danh sách thả xuống | Ảnh mũi tên như khối xBot, `alt` có dịch; khối quay dùng mũi tên vòng (Q20, 30/12, thay chữ) | Robot quay tại chỗ nên mũi tên vòng đúng hơn mũi tên rẽ. Khối cũ và khối quay bánh theo vòng vẫn dùng chữ |
| Giá trị mẫu chưa ghi trong Q13 | 2 giây; bánh trái 50, bánh phải 50; siêu âm 30 cm; thấy vạch ○○●○○; mắt S3 | Q6 ghi "[2] giây"; Rover dùng 50/50; 30 cm theo giá trị mẫu cm của Q13; mắt giữa (Q20) |
| Ô trống | Ô tốc độ trống thì 50 (khối quay bánh: 30), cm, độ, giây của khối đi, vòng trống thì 0 (lệnh trả về ngay), giây của càng trống thì 2, ô màu trống thì `None` (sai) | Không sinh mã lỗi cú pháp; khối càng lưu trước 29/12 không có ô giây nên nhận 2 (ô hiện trống trên khối) |
| API Blockly | Viết theo API cũ (`Blockly.Python[type]`, `ORDER_*`) như Rover và Thuận, đăng kí thêm vào `forBlock` nếu có | App OhStem dùng API cũ; Blockly 10 trở lên chỉ đọc `forBlock`. Kiểm cả Blockly 9.3 và 12.5: Python sinh ra giống hệt |
| Vòng "lặp lại khi / cho đến khi" | Ghi đè bộ sinh của `controls_whileUntil`: thêm `await asyncio.sleep_ms(25)` cuối thân vòng | Xem mục dưới |

### Vòng lặp lại phải nhường quyền

Cả chương trình chạy trên một vòng `asyncio`. Vòng "lặp lại cho đến khi vật phía trước gần hơn 20 cm" thân rỗng (hay chỉ đọc cảm biến) không có `await`, nên task điều khiển bánh của khối "bắt đầu di chuyển" không được chạy: bánh giữ mức điện cuối cùng, không còn bám tốc độ, khối "dừng" trong sự kiện nút BOOT cũng không chạy được. Thuận gặp đúng lỗi này và ghi đè khối đó ở cuối `visionbot_espcam/definition.js`; extension này làm giống vậy (25 ms, như Thuận). Cài cả hai extension thì bản nạp sau thắng, hai bản cùng thêm nhường quyền nên kết quả như nhau. Ghi đè này đổi Python sinh ra của một khối lõi, nhưng không đổi tên khối, số khối hay ô nhập. Các vòng "lặp lại N lần", "đếm từ … tới" không được ghi đè: thân chỉ đọc cảm biến thì vẫn chặn task bánh trong lúc chạy, nhưng vòng tự kết thúc.

## Lệch so với `docs/decisions.md`

- **Q13, giá trị mẫu:** thêm giá trị mẫu cho các ô Q13 không nói (2 giây, 50/50, 30 cm), xem bảng.
- **Ngoài Q4–Q15:** ghi đè vòng "lặp lại khi / cho đến khi" (mục trên).
- **Chữ trên khối và ô nhập theo Q20 (30/12),** thay chữ nguyên văn của Q6, Q7, Q10–Q12: tốc độ tách thành khối riêng, hướng bằng mũi tên, câu ngắn hơn ("thấy vạch", "mắt S3 thấy vạch", "vật phía trước gần hơn", "màu đang thấy").
- Số khối trong toolbox 22: các khối của Q4–Q12, thêm khối chọn cổng càng (Q8), nhóm "Kiểm tra robot" hai khối (Q19, Thắng 24/12; 30/12 đổi nhãn từ "Kiểm tra (debug)") và khối "đặt tốc độ" (Q20).

## Kiểm khi chưa có robot (21/12/2026)

```bash
npm i --prefix /dev/shm/vbot-node blockly@9
for f in definition.js languages/vi.js languages/en.js tests/blocks_test.js; do node --check $f; done
NODE_PATH=/dev/shm/vbot-node/node_modules nice -n 10 node tests/blocks_test.js      # ghi /dev/shm/vbot_blocks_program.py
nice -n 10 python3 tests/sim_blocks.py
```

- **`node --check`:** 4 file JS đạt.
- **`tests/blocks_test.js`** (Blockly 9.3.3 và 12.5.1; số liệu 21/12 là 14 mục, 24/12 thêm 3 mục về khối chọn cổng càng, đều đạt): bảng icon khớp `images/`; mọi file trong `config.json` có thật; mọi khoá chữ có ở cả `vi.js` và `en.js`; toolbox đúng 19 khối, đúng 5 nhãn theo thứ tự, khối khởi tạo trên cùng; mỗi khối trong toolbox (kèm giá trị mẫu) dựng được; mỗi khối có icon đầu câu và tooltip một dòng; chương trình mẫu dùng đủ 19 khối và một vòng "lặp lại cho đến khi" sinh đúng các dòng Python mong đợi, một dòng import; `mpy-cross` 1.26.1 dịch được chương trình sinh ra (gói trong `async def main()` vì OhStem chạy chương trình trong vòng `asyncio`).
- **`tests/sim_blocks.py`:** chạy chương trình sinh ra trên mô phỏng bước 1 và 2: khởi tạo, đi 30 cm (in 30,1), quay, chạy, dừng, mở rồi đóng càng, học màu đỏ rồi so (đúng), màu có sẵn đỏ (đúng), line S2 S3 và vật dưới 30 cm (đúng), lùi tới khi vật cách hơn 40 cm thì dừng (dừng ở 9,4 cm, vật ở 50 cm tính từ chỗ xuất phát). Chạy hết, động cơ tắt, đèn trắng bật.
- **Bước 1 và 2 vẫn đạt:** `tests/sim_motion.py` 22/22, `tests/sim_sensors.py` 22/22, `tests/sim_bench.py`.

**Thử trong app.ohstem.vn (21/12/2026, trình duyệt, không nối robot):**

- App không nhận link nhánh (`.../tree/feat/blocks`): app chỉ đọc `raw.githubusercontent.com/.../main/config.json`, rồi thử GitHub API cũng ở nhánh mặc định, nên báo "Không thể tìm thấy mục mở rộng".
- Cài bằng nút **Tải lên file zip** thì được: zip gồm các file của extension ở gốc (`git archive --format=zip -o visionbot-basic.zip HEAD config.json definition.js toolbox.xml languages poster.png vbot.py vbot_sensors.py vbot_mdv2.py vbot_imu.py`). App hỏi "Tải thư viện ... (thiết bị cần được kết nối)", tức app chép các file trong `libs` lên robot khi có robot nối.
- Nhóm VISION BOT hiện đủ 18 khối, 5 nhãn mục, icon data URI hiện ở đầu mỗi khối, giá trị mẫu 50, 30, 90, 2 đúng. App dùng Blockly 8.0.1.
- Dựng chương trình dưới "khi Yolo UNO khởi động" rồi lấy Python app sinh ra: lưu ở [`tests/ohstem_program.py`](../tests/ohstem_program.py). Khung thật của app là `async def setup()` + `async def main()` + `run_loop(main())`, có `from yolo_uno import *`. `mpy-cross` dịch được; `python3 tests/sim_blocks.py --ohstem` chạy được trên mô phỏng (đi 30 cm, quay, đóng càng, đi tới khi siêu âm dưới 20 cm thì dừng ở 41,6 cm, học màu rồi so).
- Vòng "lặp lại cho đến khi" trong app sinh `await asleep_ms(25)`: bản ghi đè nạp sau cùng thắng, ở đây là của Thuận vì cài cả hai extension; kết quả tương đương.
- **Còn lỗi nhỏ:** ô nhóm VISION BOT trong danh sách nhóm không có icon robot (khối vẫn có icon). Thêm `id="vbot"` vào `<category>` chưa sửa được. Có thể do app chỉ gắn icon cho extension cài từ GitHub, hay do trùng tên với nhóm VISION BOT của Thuận. Lượt chạy 21/12 không ghi lại ô nhóm có icon hay không: lần sau cài bằng link từ `main` thì xem lại.
- Cài chung với extension của Thuận thì danh sách có hai nhóm cùng tên VISION BOT (của Thuận màu xanh đậm `#143894`, của thư viện này màu xanh mòng két), dễ nhầm. Đổi tên nhóm là đổi thứ HS thấy, chờ Thắng chốt.

**Nhóm kiểm tra (24/12):** `tests/blocks_test.js` chạy trên Blockly 8.0.1 (bản app), 9 và 12 với 21 khối, 6 nhãn; `tests/sim_blocks.py` chạy chương trình sinh ra. Cách chạy của hai khối: `docs/step1-motion-core.md`, mục "Nhóm kiểm tra phần cứng". **Chưa chạy trên robot.**

## Thử trên robot

### Cài extension khi chưa merge

App tìm extension theo link repo; link dẫn tới nhánh `main`, còn khối đang ở nhánh `feat/blocks`. Thử theo thứ tự:

1. Cách đã thử được: MỞ RỘNG → **Tải lên file zip**, chọn zip tạo bằng lệnh `git archive` ở mục Kiểm (zip mới nhất: `/dev/shm/visionbot-basic.zip` trên máy chủ). Link nhánh (`.../tree/feat/blocks`) app không nhận.
2. Hoặc tạm đổi nhánh mặc định của repo sang `feat/blocks`, thử xong thì đổi lại:
   ```bash
   gh repo edit kdi-curriculum/visionbot-basic --default-branch feat/blocks   # thử
   gh repo edit kdi-curriculum/visionbot-basic --default-branch main          # xong thì trả lại
   ```
   App có thể lưu bản cũ: xoá extension trong app rồi thêm lại.

### Việc cần làm

1. Cài extension, kiểm nhóm khối: 22 khối, 6 nhãn mục, icon hiện ở đầu mỗi khối và mũi tên trong ô hướng (nếu icon vỡ: ghi lại, cách sửa là đưa icon lên link ảnh cố định), tooltip khi rê chuột, giá trị mẫu 50, 30, 90, 2. Mở một chương trình đã lưu từ bản khối cũ: khối có ô tốc độ vẫn còn và chạy như trước.
2. Chương trình 1, di chuyển: khởi tạo; đi tới 30 cm; quay phải 90 độ; in góc đã quay; đi lùi 30 cm. Đo bằng thước như bước 1. Thêm "đặt tốc độ 30" lên trước: cả bốn lệnh phải chậm lại; chạy lại chương trình không có khối đó: về tốc độ 50.
3. Chương trình 2, dừng: "bắt đầu di chuyển ↑", rồi "lặp lại cho đến khi vật phía trước gần hơn 20 cm" (thân rỗng), rồi "dừng". Robot phải dừng trước vật khoảng 20 cm. Thêm sự kiện "khi nhấn nút BOOT: dừng" và bấm BOOT khi robot đang đi 100 cm: robot phải dừng ngay.
4. Chương trình 3, càng: cắm càng ở M3, không dùng khối khởi tạo càng; mở càng 2 giây (phải mở ra, hết hành trình), đóng càng 2 giây (phải khép lại), đóng càng lần nữa (vẫn chạy đủ 2 giây rồi tắt); thử 1 và 5 giây; mở một chương trình đã lưu từ trước 29/12 (khối càng phải còn đó, chạy 2 giây); chuyển dây sang cổng khác, thêm khối "khởi tạo càng ở cổng" đúng cổng đó rồi mở, đóng; bỏ khối đó, chạy lại: càng phải về M3; mở càng khi robot đang chạy sau "đặt tốc độ 30", "bắt đầu di chuyển ↑" (robot phải dừng rồi mới mở).
5. Chương trình 4, line và màu: lặp lại mãi, in "mắt S3 thấy vạch", "thấy vạch ○●●○○"; học màu ("đặt biến màu đỏ thành màu đang thấy" khi đặt trên giấy đỏ) rồi in "đang thấy màu giống (biến)" và "đang thấy màu đỏ" khi đưa qua các màu.
6. Xem dòng in `VisionBot: ...` trong cửa sổ terminal của app (nhắc khởi tạo, thiếu cảm biến, dừng vì bị chặn).
7. Nút Dừng của app (sửa sau sự cố 22/12, `docs/step2-sensors.md` mục "Nút dừng của app"). Khi bấm Dừng, app gửi Ctrl-C, `run_loop()` của firmware in `App stopped`, robot in lời chào MicroPython, rồi app mới chạy `exec('try: stop_all()\nexcept: pass')`. Lúc đó `stop_all()` chạy được là bản rỗng của `boot.py`, nên **không dựa vào `stop_all()`**: `vbot` tắt motor ngay lúc Ctrl-C, ở cuối `run_loop()` đã bọc. Kiểm, robot kê bánh lên trước rồi mới đặt xuống sàn trống, có người chặn phía trước:
   - Bánh: chương trình `await robot.setup(E1, E2)`, `await robot.set_wheels(20, 20)`, rồi lặp chờ. Chạy 2 s rồi bấm Dừng. Bánh phải đứng trong khoảng 0,5 s sau khi bấm (BLE tới robot khoảng 0,1 đến 0,3 s, phanh 150 ms), robot đi thêm dưới 3 cm. Terminal có `App stopped`. Lặp 3 lần, thêm 1 lần ở `set_wheels(60, 60)`.
   - Càng: chương trình `await robot.gripper('open', 5)` khi càng đang đóng, bấm Dừng sau khoảng 1 s: động cơ càng phải tắt ngay, càng dừng giữa chừng.
   - Bấm Dừng lúc robot đang khởi tạo (chưa chạy bánh): không lỗi, bánh không chạy.

Ghi lại chỗ nào lệch (khối, chữ, icon, hành vi) để sửa trước khi merge.
8. Kiểm tra phần cứng, **kê robot cho hai bánh khỏi mặt bàn**: dán một vạch trên mỗi lốp và một vạch mốc trên thân; in "điện áp pin (V)"; "quay bánh cả hai tới 10 vòng tốc độ 30", xem vạch có về đúng mốc và đọc hai dòng terminal; lặp ở tốc độ 5 và 100, rồi "lùi"; "quay bánh trái" thì bánh phải đứng yên; giữ một bánh, sau 2 giây phải dừng và báo bị chặn; bấm Dừng giữa chừng, bánh phải đứng ngay.
