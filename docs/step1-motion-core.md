# Bước 1: lõi chuyển động (Python)

Lõi chuyển động của thư viện `visionbot-basic`, viết bằng MicroPython, chạy trong `asyncio` như các thư viện OhStem. Chưa có khối Blockly (bước 3). Thiết kế theo `docs/decisions.md`: Q3, Q5, Q6, Q7, Q14, Q15, Q17, Q18.

**Trạng thái (22/12/2026): đã chạy trên robot một lượt pin đầy.** Quay êm (24/12, mục Q3 dưới) mới kiểm trên mô phỏng, chưa chạy trên robot. Tối 21/12 robot `ohstem-yolo-uno-ec34` (pin 7,3 đến 7,5 V) chạy bộ đo với code này, đo bằng camera: tốc độ 1, 2, 10, 50, 100; đi 30 cm; quay 90°, 180°, 360° mỗi góc 5 lần; giả hỏng gyro. Chưa đo: 100 cm, chặn bánh, pin yếu, đo bằng thước. Kết quả đối chiếu Q18: `docs/completeness.md`. PR #4 (`fix/smooth-low-speed`) sửa bộ điều khiển bánh theo số đo này.

## File

| File | Nội dung |
|---|---|
| [`vbot.py`](../vbot.py) | Lớp `VisionBot` và đối tượng dùng sẵn `robot`. Tên khác `visionbot.py` của Thuận để nạp chung không ghi đè |
| [`vbot_mdv2.py`](../vbot_mdv2.py) | Driver động cơ V2, chép từ `visionbot_espcam/mdv2.py` nhánh `fix/motion-control` (13293a1). Chỉ đổi phần import: không cần `constants.py` và `utility.translate` của Thuận, nên chạy được khi chưa cài thư viện của Thuận. Hằng cổng (`E1`, `M4`...) là số nguyên thường, không dùng `const()` |
| [`vbot_imu.py`](../vbot_imu.py) | Đọc MPU6050 tối giản: gyro Z và gia tốc kế, đặt lọc 44 Hz, thang ±1000 độ/giây như `rnd/tools/main_ble.py` |
| [`tests/sim_motion.py`](../tests/sim_motion.py) | Mô phỏng CPython cho logic lõi (22 bài) |
| [`tests/sim_recovery.py`](../tests/sim_recovery.py) | Khởi tạo và hồi phục: MPU ngủ, mạch động cơ không trả lời, pin yếu (16 bài, 24/12) |
| [`tests/sim_smooth.py`](../tests/sim_smooth.py) | Bảng độ mượt của bánh (đứng yên lâu nhất, dao động tốc độ, lắc hướng) trên mô hình có ma sát dính rồi trượt (22/12) |
| [`tests/sim_drive.py`](../tests/sim_drive.py) | Đi thẳng trên mô hình robot khớp theo trace 24/12: không dao động, không giật lùi cuối lệnh, sai quãng, quay, tốc độ thấp, lệnh phanh lỗi, dừng êm của đi theo giây và `stop()` (24 bài, 24/12) |
| [`tests/sim_turn.py`](../tests/sim_turn.py) | Quay tại chỗ êm trên mô hình robot 24/12: vượt đích, lùi lại, quay ngược bánh, số đợt điện cuối lệnh, gia tốc góc, `stop()` giữa lệnh quay (3 bài kiểm, 1 bài báo thời gian, 24/12) |
| [`tests/sim_debug.py`](../tests/sim_debug.py) | `turn_wheel()` và `battery()` trên mô phỏng kê bánh (24/12) |
| [`tests/sim_bench.py`](../tests/sim_bench.py) | Chạy thử `tools/run_tests.py` và `tools/robot_bench.py` trên mô phỏng, giả BLE và giả người đo |
| [`tools/vbot_link.py`](../tools/vbot_link.py) | Nối BLE (Linux và Windows), nạp code vào RAM qua raw REPL, gửi lệnh |
| [`tools/robot_bench.py`](../tools/robot_bench.py) | Chương trình phía robot nhận lệnh đo qua BLE |
| [`tools/run_tests.py`](../tools/run_tests.py) | Bộ đo Q17 chạy từng bước, hỏi số đo bằng thước, ghi CSV |

## API

```python
from vbot import *

await robot.setup(E1, E2)                       # bánh trái E1, bánh phải E2 (mặc định)
await robot.move_distance('forward', 30, 50)    # 'forward' | 'backward', cm, tốc độ 0..100
await robot.turn_angle('right', 90, 50)         # 'left' | 'right', độ, tốc độ
await robot.move_time('left', 2, 50)            # 'forward' | 'backward' | 'left' | 'right', giây, tốc độ
await robot.move('forward', 50)                 # chạy mãi, trả về ngay
await robot.set_wheels(30, -30)                 # bánh trái, bánh phải -100..100, trả về ngay
await robot.stop()                              # phanh rồi nhả
robot.distance()                                # cm đã đi, trung bình hai bánh, tới là dương
robot.angle()                                   # độ đã quay, quay phải là dương
robot.reset_distance_angle()
await robot.turn_wheel('left', 'forward', 10, 30)  # kiểm phần cứng, kê bánh: 'left' | 'right' | 'both', số vòng
robot.battery()                                 # điện áp pin (V), -1 khi không đọc được
```

| Lệnh | Khối dự kiến (Q6, Q7) | Chờ xong | Trả về |
|---|---|---|---|
| `setup(left, right)` | khởi tạo Vision Bot bánh trái [E1] bánh phải [E2] | có (khoảng 1,2 giây) | |
| `move_distance(dir, cm, speed)` | di chuyển [tới/lùi] [30] cm tốc độ 50 | có | `True` khi tới đích; `False` khi bị cắt, bị chặn, hết giờ |
| `turn_angle(dir, deg, speed)` | quay [trái/phải] [90] độ tốc độ 50 | có | như trên; `False` cả khi còn sai quá 2 độ sau 3 lần đẩy tiếp |
| `move_time(dir, s, speed)` | di chuyển [...] tốc độ 50 trong [2] giây | có (thêm đoạn giảm tốc khi đi tới, lùi nhanh hơn 130 độ bánh/giây) | `True` khi hết giờ bình thường |
| `move(dir, speed)` | di chuyển [...] tốc độ 50 | không | |
| `set_wheels(l, r)` | bánh trái [_] bánh phải [_] | không | hai số 0 thì phanh rồi nhả |
| `stop()` | dừng | có (giảm tốc nếu đang đi thẳng nhanh, rồi 150 ms phanh) | |
| `distance()`, `angle()` | quãng đường đã đi (cm), góc quay của robot (độ) | | số, làm tròn 0,1 |
| `reset_distance_angle()` | đặt lại quãng đường và góc về 0 | | |
| `turn_wheel(wheel, dir, revs, speed=30)` | quay bánh [trái/phải/cả hai] [tới/lùi] [10] vòng tốc độ [30] | có | `True` khi mọi bánh đã chọn dừng lệch không quá 5 độ; `False` khi bị cắt, bị chặn, hết giờ, mất I2C, lệch hơn (`inexact`) |
| `battery()` | điện áp pin (V) | | số vôn (bước 0,1); -1 khi không đọc được mạch động cơ |

`robot.last_result` ghi lí do kết thúc lệnh gần nhất: `done`, `cut` (lệnh khác hay `stop()` cắt), `stopped`, `blocked_left`, `blocked_right`, `timeout`, `inexact`, `i2c`, `error`. Bench dùng trường này; khối không cần.

## Cách chạy bên trong

**Bám vị trí từng bánh (Q15).** Mỗi bánh có một góc tham chiếu chạy theo tốc độ đặt. Duty = bù thuận `kv × tốc độ` + `kp × sai góc` + mức vượt ma sát nghỉ (`dead`, 28% bánh trái, 26% bánh phải) + `boost`. `boost` tăng 40%/giây khi bánh tụt quá 3 độ (tối đa 50%), tức bánh bị ghì hay pin yếu thì lực tự tăng tới khi bánh nhúc nhích. Không có PID tốc độ, nên tốc độ 1 (12 độ bánh/giây) vẫn chạy: tham chiếu nhích dần, bánh tụt thì lực tăng. Tham chiếu dừng chờ khi một bánh tụt quá 40 độ, để bánh bị chặn không dồn lực.

**Chạy mượt (sửa 22/12 và 24/12, `smooth` 1).** Đo trên robot tối 21/12 (pin 7,5 V): tốc độ 1 có bánh đứng yên 1.220 ms (Q18 không đạt), tốc độ 2 đứng 550 ms. Nguyên nhân là bộ điều khiển cũ (nay là `_wheel_out_v1`, chọn lại bằng `set smooth 0`): duty nhảy bậc 0 ↔ `dead + boost` theo dấu của `kv × tốc độ + kp × sai góc`, và `boost` là rơ-le (tăng 40%/giây khi tụt quá 3 độ, giảm 80%/giây). Bánh vọt qua tham chiếu, bị cắt về 0, đứng chờ tham chiếu đuổi kịp rồi chờ `boost` lớn lại. Ở tốc độ 50 cái rơ-le đó còn làm hai bánh dao động ngược pha, robot lắc trái phải 4,9 đến 7,4 độ (mô phỏng). Bộ điều khiển mới:

- Dưới `pulse_dps` (70 độ bánh/giây, tức tốc độ dưới 6): **xung đều**. Mỗi `pulse_ms` (100 ms) bắt đầu một chu kì; bánh còn sau tham chiếu thì được một xung `pulse_on_ms` (30 ms; 20 ms trước 22/12, robot 21/12 đứng 470/870 ms với 20 ms, 310/510 ms với 30 ms) mức `dead + pulse + kp × sai góc`, xung tắt sớm khi bánh vượt tham chiếu `pulse_cut` (0,5 độ). Mức `pulse` tự học theo từng bánh và giữ sang lệnh sau: xung không làm bánh nhích `pulse_min` (0,3 độ) thì tăng `pulse_up` (2%, gấp 2, gấp 3 nếu trượt liên tiếp); nhích quá hai bước thì giảm `pulse_down` (1%). Bánh tụt quá một bước (tối thiểu 3 độ) thì xung dài ra theo số bước tụt, tối đa `pulse_stretch` (3) lần. Bánh nhích từng bước nhỏ đều đặn (khoảng 1,2 độ ở tốc độ 1), nên không đứng lâu hơn vài chu kì.
- Từ `pulse_dps` trở lên (sửa 24/12, lỗi L4 "đi khựng", theo hai trace robot 24/12): động cơ hộp số dưới tải của robot đáp ứng duty **chậm** (khoảng 0,3 giây) và gần **tuyến tính**, tốc độ bánh ≈ `gain` × (duty − `run`):
  duty = `run + v / gain + kp_run × độ tụt + boost + kd_run × (v − tốc độ đo)`, cộng phần khởi động khi bánh còn đứng (`dead + pulse` giảm dần tới `run_dps`, cộng `kick` tăng dần khi bánh tụt mà không quay).
  - `run` (9% trái, 15% phải) và `gain` (28, 33 độ/giây mỗi %) là mô hình động cơ; `dead` chỉ để khởi động.
  - `kd_run` là phần hãm theo tốc độ: bánh đang nhanh hơn lệnh thì duty giảm ngay, không chờ vượt vị trí tham chiếu. Thiếu nó thì vòng điều khiển dao động với động cơ chậm.
  - `boost` là tích phân của độ tụt (`boost_ki` 0,22 %/(độ × giây), từ −`boost_min` đến `boost_max`), bù khi robot, sàn hay pin khác mô hình; ngừng tích khi duty chạm 0 hay 100.
  - Duty không âm khi đang chạy (bánh nhanh thì thả trôi, không đẩy lùi). Đổi không quá `duty_slew` (400 %/giây), trừ lúc bật từ 0 và lúc về 0.
  - Bánh đang giảm từ tốc độ cao xuống dưới `pulse_dps` mà còn quay nhanh (từ 2 × `pulse_dps`) thì vẫn theo bộ tốc độ, không nhận xung khởi động toàn phần.
  - Duty gửi xuống driver theo bước 0,1% (`duty_fine` 1). `set duty_fine 0` để về số nguyên như cũ.

- Tham chiếu đứng yên (`set_wheels` một bánh 0, hay một bên đang đổi chiều): bánh đã đứng thì giữ như cũ, bánh còn trôi thì xem mục dừng ở dưới.
- `dead_left`, `dead_right` đổi bằng `set` có tác dụng ngay (trước đây chỉ sau `setup`).

  **Trước đó (22/12)** duty = `run + ((v + 3 × độ tụt) / 264)² + 0,6 × độ tụt + boost`, `run` 27,5%, `boost_ki` 0,25. Trên robot 24/12 (pin 7,8 V) đi 80 cm tốc độ 30 bánh lên xuống giữa khoảng 160 và 530 độ/giây, chu kì khoảng 0,8 giây, điện 3 đến 37%: điện nền cao hơn thực tế khoảng 10%, hệ số theo độ tụt quá mạnh cho động cơ chậm, không có phần hãm.

**Dừng cuối lệnh đi thẳng (sửa 24/12, lỗi L9 "giật khi dừng").** Trước đó tham chiếu dừng ở đích rồi giữ vị trí bằng lực nhảy bậc hai chiều tới 0,6 giây mới phanh; trên robot bánh giật tới lui. Bây giờ:

- Tham chiếu giảm tốc (`end_decel` 300 độ/giây²) về `v_end` (75 độ bánh/giây) trước đích `end_deg` (25 độ bánh), rồi chạy tiếp quá đích (tối đa 60 độ) để bánh còn thiếu vẫn được đẩy. Ba số này trước 24/12 chiều là 600, 100, 45: bản chậm hơn, êm hơn đã thử trên robot ở tốc độ 30 (đi 80 cm), cho "ok", rồi thành mặc định.
- Phanh cả hai bánh khi quãng còn lại ≤ quãng sẽ trôi = `coast_s` (0,08 giây) × tốc độ hai bánh. Không giữ vị trí, không đẩy lùi. Lệnh phanh lỗi I2C thì ngắt điện ngay (thử tối đa 5 lần), không để bánh chạy tiếp hết 150 ms chờ phanh.
- Quay bằng encoder (khi cảm biến góc hỏng) dừng cùng cách, quãng trôi tính bằng một nửa (lốp bị chà khi quay tại chỗ, đoán, chưa đo).
- `set_wheels` cho một bánh về 0 khi bánh còn trôi: tham chiếu đi theo bánh tới khi đứng, không kéo ngược lại.
- Quay bằng cảm biến góc: bánh chạy trước bánh kia quá `turn_sync` thì tạm thả (trước chỉ tham chiếu chờ).

**Dừng êm khi hết giờ và khi gọi `stop()` (24/12, L12).** `move_time` và `stop()` trước đó phanh gấp từ hết tốc độ trong `_finish`: trên mô phỏng bánh giảm tốc tới 3.600 độ/giây² ở tốc độ 30, 5.400 ở tốc độ 50, 9.000 đến 12.000 ở tốc độ 100. Bản đầu của sửa này (giảm điện tuyến tính, vòng hở) làm robot trôi thêm 33 cm ở tốc độ 80, 48 cm ở tốc độ 100 và lệch hướng tới 34 độ, nên đã bỏ. Nay **vòng chạy sẵn có làm việc đó**:

- Hết giờ của `move_time` (đi tới, lùi), hay `stop()` lúc robot đi thẳng nhanh, thì vòng `_run_wheels` hay `_run_cont` hạ **tham chiếu tốc độ** về `v_end` với gia tốc `max(soft_decel, v² / (2 × chỗ))`, `chỗ = soft_deg - soft_lag × v` (độ bánh; động cơ chậm hơn tham chiếu nên robot nhanh thì chừa ít chỗ hơn). Gyro vẫn giữ hướng như lúc đi, `_wheel_out` trừ thêm `soft_ff × gia tốc hãm / gain` ở duty để duty xuống sớm bằng độ trễ của động cơ. Khi tham chiếu tới `v_end` (và bánh xuống gần đó, tối đa `soft_wait_ms`), vòng phanh như cuối `move_distance`.
- `stop()` gọi từ task khác **không `_claim()`** khi robot đang đi thẳng nhanh: nó đặt `_stop_req` rồi chờ, vòng đang chạy tự giảm tốc, phanh, kết thúc lệnh với `last_result` `stopped`. Lệnh bị cắt trả `False` và `stop()` trả về cùng lúc, sau 0,5 đến 0,8 giây (tốc độ 50), nên khối kế tiếp chạy khi robot đã đứng. Lệnh mới (`_claim()`), `stop_now()` cắt vòng ngay; `move()` hay `set_wheels()` mới (kể cả cùng tốc độ) giữa lúc `stop()` đang giảm hay đang phanh lấy lại lệnh dừng. Vòng chạy không điều khiển bánh quá 100 ms (task của lệnh bị huỷ, không đọc được encoder), hay quá 3 giây vẫn chưa xong, thì `stop()` phanh gấp như cũ.
- `set_wheels(l, r)` hai bánh khác tốc độ (đang cua): hai bánh giảm cùng thời gian, giữ tỉ lệ tốc độ (60/40 thì đi thêm theo tỉ lệ 1,6), không giữ hướng bằng gyro.
- Chỉ khi hai bánh quay **cùng chiều** nhanh hơn `soft_dps` (130 độ bánh/giây, tốc độ 10,8 trở lên) và đang được cấp điện (`_drive` trong 200 ms qua). `stop()` lúc robot đứng, hay ngay sau một lệnh vừa xong (đang phanh 150 ms), không cấp điện lại cho bánh.
- Giữ nguyên phanh hay cắt ngay: `stop_now()` và nút Dừng của app, bánh bị chặn, hết giờ (`timeout`), lỗi I2C, kết thúc `move_distance`, `turn_angle`, `turn_wheel`, `set_wheels(0, 0)` và `move` về 0. Quay tại chỗ theo giây (`move_time('left')`) và `stop()` giữa lúc quay vẫn phanh gấp (giảm êm làm robot quay thêm 58 độ ở tốc độ 30, 136 độ ở tốc độ 50 trên mô phỏng). Bánh bị chặn lúc đang giảm vẫn tắt: vòng kết thúc rồi phanh, nhả. Ghi điện lỗi I2C thì tắt bánh (như mọi vòng đi thẳng), góc quay và encoder đọc đủ lúc giảm.
- Tham số trong `robot.p`: `soft_stop` (0 tắt, phanh gấp như trước), `soft_dps` 130, `soft_decel` 950 độ/giây², `soft_deg` 300, `soft_lag` 0,18 giây, `soft_ff` 0,17 giây, `soft_wait_ms` 25.
- Hệ quả cần chừa: robot **trôi thêm** sau khối dừng hay hết giây (xem bảng ở mục "Dừng êm", mô phỏng): tốc độ 30 thêm 3,7 cm so với phanh gấp, tốc độ 50 thêm 9,2 cm, tốc độ 80 thêm 8,7 cm, tốc độ 100 thêm 6,8 cm; trôi tổng cộng ở robot danh định tối đa 12 cm, tệ nhất trong ma trận 14,6 cm. Dừng trước vật cản bằng cảm biến (đợi `sonar_cm() < N` rồi `stop()`) thì chừa khoảng đó. `move_time` và `stop()` lâu hơn đoạn giảm: `move_time('forward', 1, 50)` khoảng 1,74 giây.

**Cái gì đo trên robot, cái gì là mô phỏng (24/12).** Trên robot chỉ chạy `dung_em.py` (bản thử giảm điện vòng hở, nay đã bỏ; ba số `v_end`, `end_decel`, `end_deg` ở trên là của bản đó) ở tốc độ 30: đi 80 cm rồi lùi 2 giây, người chạy nói "ok rồi". Chưa có số terminal, chưa thử tốc độ khác. **Cách giảm tốc trong vòng của bản này chưa chạy trên robot lần nào**, chỉ đã chạy trên mô phỏng với hai giả định chưa đo: trễ 30 ms và `tau_brake` 0,08 giây. Cách đó cùng một vòng với `move_distance` (đã chạy êm trên robot).

**`coast_s` chưa đo trên robot.** Mô phỏng với động cơ phanh tức thì tới phanh rất chậm vẫn sai dưới 1 cm. Nếu robot thật dừng thiếu đều thì giảm `coast_s`, vượt đều thì tăng.

**Thang tốc độ.** Tốc độ 100 = 200 RPM bánh = 1.200 độ bánh/giây ≈ 68 cm/giây (bánh 65 mm). Tốc độ kẹp 0..100; lệnh có hướng lấy trị tuyệt đối; `set_wheels` kẹp -100..100.

**Đi thẳng (Q3).** Hai bánh bám chung một tiến độ (tăng tốc, giảm tốc theo căn bậc hai quãng còn lại), encoder đo quãng đường, dừng như mục trên. Gyro giữ hướng: lệch hướng cộng một độ lệch vị trí ngược nhau vào tham chiếu hai bánh (P 1, I 3 độ bánh mỗi độ robot, tích phân tối đa 30 độ × giây, độ lệch tối đa 60 độ bánh; trước 22/12 là I 2, tích phân 5, độ lệch 30). Phanh giữ 150 ms rồi nhả (Q14). Sửa 22/12 vì robot 21/12 lùi 20 cm tốc độ 10 xoay trái 10 độ, trong khi hai bánh đã lái phải tương đương 10 độ: thân xe trượt khoảng 1 độ mỗi cm khi lùi, tích phân cũ bị chặn ở 10 độ bánh nên không kéo lại được.

**Quay tại chỗ (Q3).** Ba pha. Quay êm (24/12): **chỉ kiểm trên mô phỏng, chưa chạy trên robot.** Trước 24/12 pha 3 là xung chốt hai chiều của `main_ble.py` (14/10); trên mô hình robot 24/12 nó vượt đích 3 đến 8 độ, lùi lại 8 đến 23 độ, 2 đến 5 đợt điện ở 20% cuối góc.

1. Hai bánh bám tham chiếu ngược chiều, chung một tiến độ (từ 22/12), để robot quay quanh giữa trục. Robot 21/12 quay 180 độ thì bánh quay lùi chỉ đi được một nửa bánh quay tới (519 so với -245 độ), trục bánh trôi 4 đến 8 cm. Tham chiếu chờ khi bánh chậm tụt quá `turn_sync` (20 độ bánh); bánh nhanh hơn bánh kia từ `turn_lead` (10 độ bánh) thì điện của nó giảm dần, tới `turn_sync` thì bằng 0 (trước 24/12: cắt hẳn ở `turn_sync`; cắt hẳn sớm hơn thì bánh đứng rồi khởi động lại có cú giật, cắt muộn thì trục trôi). Tốc quay lệnh giảm theo góc còn lại đo bằng gyro: `sqrt(turn_min_dps² + 2 × turn_decel × (góc còn lại − turn_end_deg − tốc quay × turn_pred_s))`, với 150 độ/giây², 30 độ/giây, 8 độ, 0,4 giây. Số trừ `tốc quay × turn_pred_s` là quãng robot còn lao trong lúc motor chậm chạp (khoảng 0,3 giây) chưa kịp giảm, nên robot giảm tốc sớm hơn; 8 độ cuối đi ở 30 độ/giây (bánh khoảng 75 độ/giây, trên `pulse_dps`, nên không chạy theo xung). Khi robot quay nhanh hơn lệnh, tham chiếu chỉ được đi trước bánh chậm một chút (`turn_ref_s` 0,1 giây theo tốc độ, ít nhất 4 độ bánh): bánh nhả điện ra thay vì đuổi theo tham chiếu đã chạy trước. Gyro thấy robot quay nhanh hơn lệnh quá `overspeed` (60 độ/giây, trước 15) thì ngắt điện, thả trôi.
2. Phanh khi góc còn lại nhỏ hơn tốc quay × `lead` + 0,3 độ, chờ robot đứng yên, học `lead` từ quãng trôi. `lead` bắt đầu 0,15 giây (trước 0,06): lần quay đầu dừng thiếu rồi đẩy tiếp, không vượt đích. Robot 21/12 học được 0,05 đến 0,06 giây.
3. Còn thiếu từ `tol` (1 độ): đẩy tiếp **cùng chiều quay**, điện bắt đầu `creep_duty` 15%, tăng `creep_rate` 40%/giây trong lúc robot còn quay chậm hơn 15 độ/giây, nhanh hơn 30 độ/giây thì thả điện; phanh lại khi quãng trôi (tốc quay × `lead`) chạm đích. Tối đa `nudges` 3 lần, mỗi lần tối đa 1,5 giây. Vượt đích thì để nguyên, **không bao giờ quay ngược**. Sai quá 2 độ thì trả `False` (`inexact`).

Sau mỗi lần quay từ 30 độ, thư viện học hệ số bù trượt `turn_ratio` (độ bánh mỗi độ robot, bắt đầu 2,74; lý thuyết không trượt 116,6 / 65 = 1,79).

**Hướng mục tiêu nối tiếp.** Các lệnh chính xác (đi N cm, quay N độ, đi N giây theo hướng tới/lùi) nối tiếp nhau theo hướng đã lệnh, không theo hướng đo được, nên sai số không cộng dồn: đi vuông 4 cạnh về đúng hướng ban đầu. Lệnh bị cắt, lệnh quay theo giây, `set_wheels`, `move` quay, hoặc robot lệch quá 15 độ so với hướng lệnh (bị nhấc lên, bị xoay tay) thì lấy hướng hiện tại làm mốc mới.

**Cảm biến góc hỏng (Q3).** Coi là hỏng khi: 10 lần đọc I2C lỗi liên tiếp; 100 lần đọc liền nhau giống hệt; 3 lần nhảy (trên 800 độ/giây, hay đổi quá 400 độ/giây giữa hai lần đọc); khi quay, encoder ước đã quay trên 45 độ mà gyro dưới 30% số đó, hay gyro quá 2,5 lần + 30 độ. Khi đó in `VisionBot: cảm biến góc hỏng (lí do), từ giờ quay theo encoder (bù trượt x)`, lệnh quay đang chạy làm tiếp phần còn lại bằng encoder, góc đọc ra tính từ hiệu hai bánh chia `turn_ratio`. Trạng thái hỏng giữ tới lần `setup()` sau.

  Sửa 22/12 (robot 21/12 báo nhầm khi càng quẹt hộp lúc quay và khi lùi va vào vật): bánh trượt không phải gyro hỏng. Đi thẳng thì luôn tin gyro, bỏ phép so với encoder (trước đây lệch 25 độ là tắt gyro). Khi quay mà gyro lệch xa encoder: nếu 20 lần đọc gần nhất giống hệt hay đã có lần nhảy thì vẫn là hỏng hẳn như trên; còn lại là lỗi mềm: in `VisionBot: cảm biến góc lệch xa góc tính từ encoder (bánh trượt, va chạm hay cảm biến hỏng): lệnh này quay theo encoder ..., lệnh sau dùng lại cảm biến góc`, lệnh này làm nốt bằng encoder, lệnh sau dùng lại gyro. Kiểu giả hỏng `weak` vì vậy bị phát hiện lại ở mỗi lần quay.

**Hiệu chỉnh gyro.** `gyro_scale` (mặc định 1) nhân vào tốc quay đọc được. Camera 21/12: robot quay nhiều hơn số gyro 0,75 đến 1,5% (360 độ lố 2,7 độ); thử `set gyro_scale 1.0075` đến `1.01` rồi đo lại bằng camera.

**Bánh bị chặn (Q3).** Bánh tụt sau tham chiếu từ 15 độ mà 2 giây không quay thêm 5 độ: phanh, nhả, in `VisionBot: dừng vì bánh trái bị chặn (2.0 giây không quay)`. Mỗi lệnh có điểm kết thúc còn có giới hạn thời gian: gấp đôi thời gian dự tính + 3 giây.

**Dừng, thay lệnh (Q14).** Mỗi lệnh mới hay `stop()` tăng một số thế hệ; vòng điều khiển cũ thấy số đổi thì thoát ngay và không chạm động cơ nữa. Vì vậy `stop()` gọi từ task khác (khối "khi nhấn nút BOOT") cắt được lệnh đang chờ; lệnh bị cắt trả `False` và chương trình chạy tiếp khối sau. Lệnh không chờ (`move`, `set_wheels`) chạy trong một task nền dùng chung. Gọi lại khi task đó còn chạy (vòng lặp dò line gọi "di chuyển tới" hay "bánh trái _ bánh phải _" mỗi vài chục ms) thì chỉ đổi tốc độ đích, bánh chuyển dần sang tốc độ mới, không khởi động lại từ 0. Đổi giữa đi thẳng và quay cũng vậy; khi đi thẳng thì gyro giữ hướng. Lệnh có điểm kết thúc hay `stop()` làm task đó tự thoát.

**Lỗi I2C (sau review 21/12).** Một lần ghi I2C lỗi (dây lỏng) làm lệnh đang chạy kết thúc: tắt động cơ, in `VisionBot: dừng vì lỗi kết nối với mạch động cơ (...)`, lệnh trả `False`, `last_result` là `i2c`. Không ném lỗi vào chương trình HS.

**Chạy lại chương trình không reset.** Task đọc góc nền báo "còn sống" mỗi vòng; `setup()` thấy nó ngừng quá 0,5 giây thì tạo task mới, và ghi lại cấu hình MPU6050 (kể cả bộ lọc 44 Hz mà lệnh càng bị cắt giữa chừng có thể để tắt).

**Khởi tạo (Q5).** `setup()` tạo driver, đặt chiều bánh phải ngược bánh trái (theo bên, không theo cổng), hiệu chỉnh gyro 1 giây với LED vàng (`neopix.show(0, ...)` của `yolo_uno`), xong thì LED xanh 0,2 giây. Trong lúc hiệu chỉnh mà robot bị động (độ lệch chuẩn gyro từ 0,5 độ/giây hay dao động từ 4 độ/giây) thì in nhắc, LED đỏ, hiệu chỉnh lại (tối đa 4 lần). Khi robot đứng yên quá 0,5 giây giữa các lệnh, thư viện tự theo dõi độ lệch gyro và không cộng phần nhiễu nhỏ hơn 0,5 độ/giây vào góc. Chưa gọi `setup()` mà gọi lệnh di chuyển thì in `VisionBot: chưa có khối khởi tạo, tự khởi tạo (bánh trái E1, bánh phải E2)` rồi tự khởi tạo.

**Khởi tạo khi có trục trặc (24/12).** Robot 24/12 in `cảm biến góc hỏng (số đọc không cập nhật)` rồi `lỗi kết nối với mạch động cơ ([Errno 19] ENODEV)`. Nhiều khả năng do sụt nguồn hay giắc lỏng, **chưa xác nhận**. Phần mềm không chữa được mất nguồn; `setup()` chỉ hồi phục được khi nguồn đã có lại và báo rõ khi chưa. **Phần này mới kiểm trên mô phỏng (`tests/sim_recovery.py`), chưa chạy trên robot.**

- **Mạch động cơ không trả lời:** thử lại trong khoảng 1 giây (`_MD_WAIT_MS`). Vẫn không được thì in `VisionBot: không thấy mạch động cơ, kiểm công tắc nguồn, pin và dây cắm rồi chạy lại (...)` và dừng chương trình (`RuntimeError`). Áp dụng cho `setup()`, lệnh tự khởi tạo và càng khi chưa khởi tạo. Ở hai chỗ sau cùng này lệnh không trả `False` như lỗi giữa chừng.
- **Cảm biến góc:** mỗi lần `setup()` ghi lại đủ cấu hình MPU6050 (đánh thức, lọc 44 Hz, thang ±1000 độ/giây), kể cả khi đối tượng còn từ lần chạy trước: chip vừa mất điện sẽ ngủ và trả số không đổi. Cảm biến chưa trả lời thì thử 3 lần. Lúc hiệu chỉnh mà số đứng im hay không đọc được thì cấu hình lại và đo lại một lần rồi mới bỏ.
- **Pin:** `setup()` đọc `battery()` của MDV2. Dưới 3 V: in cảnh báo công tắc nguồn tắt hoặc chưa cắm pin. Dưới 6,5 V: in cảnh báo pin yếu. Cả hai kèm số V, không chặn chương trình; đọc lỗi thì bỏ qua. Ngưỡng 6,5 V nằm dưới mức pin yếu 6,8 V của Q15/Q18, là mức thư viện vẫn phải chạy.
- **Dừng app giữa lúc khởi tạo:** `stop_now()` bỏ cờ "đang khởi tạo", để lần chạy sau (không reset) không chờ mãi. asyncio còn giữ chương trình cũ và cho nó chạy tiếp ở lần sau, nên `setup()` cũ thấy mình đã bị cắt thì tự kết thúc (`CancelledError`), không chạy chồng với `setup()` mới. `stop()` khi `setup()` vừa hỏng vẫn gửi lệnh dừng hai bánh.
- **Quay bằng encoder mà mất mạch động cơ:** đếm quá 20 lỗi thì dừng với `dừng vì mất kết nối với mạch động cơ` như ba vòng điều khiển kia (trước đó lệnh chạy mãi).
- **Mạch động cơ chập chờn đúng lúc tắt bánh (24/12):** lệnh tắt hai bánh ở cuối lệnh hay khi lỗi được thử lại tới 5 lần, cách 5 ms. Trước đó chỉ thử một lần: hỏng thì lệnh trả `False` mà bánh vẫn quay. Mất hẳn kết nối thì vẫn không tắt được bánh từ phần mềm, phải tắt nguồn.
- **Chưa làm:** đánh thức lại cảm biến góc khi nó đứng số **giữa lúc đang chạy**. Vẫn chuyển sang encoder như cũ tới lần `setup()` sau, vì trong lúc chip ngủ không biết robot đã quay bao nhiêu và gyro cần thời gian khởi động lại.

## Mô hình robot và bài kiểm đi thẳng (24/12)

`tests/sim_drive.py` (`nice -n 10 python3 tests/sim_drive.py`, khoảng 25 giây). Mô hình mỗi bánh: tốc độ tiến tới `gain × (duty − ma sát)` với hằng số thời gian 0,3 giây, `gain` 26 / 31, ma sát 5,7 / 12,1%, trễ truyền lệnh vài ms, vòng điều khiển khoảng 20 ms như trên robot. Số trace ở `tests/data/trace_80cm*.csv`.

| | Robot 24/12 (đo) | Mô hình, cùng bộ điều khiển cũ |
|---|---|---|
| Thông số cũ: tốc độ bánh | 162..531 độ/giây, chu kì 0,77 giây | 95..577, chu kì 0,79 giây |
| Thông số cũ: bánh lùi cuối lệnh | 45 độ | 122 độ |
| Thông số nhẹ: tốc độ bánh | 267..457 độ/giây | 301..389 |
| Thông số nhẹ: bánh lùi cuối lệnh | 75 độ | 71 độ |

Mô hình khớp đúng kiểu nhưng **dao động mạnh hơn robot** ở thông số cũ, nhất là đoạn cuối; trễ 30 đến 60 ms còn phóng đại thêm.

Bản sửa trên mô hình (**chỉ mô phỏng, chưa chạy trên robot**), tính cả trễ 0 đến 60 ms, `gain` ±20%, pin 6,8 và 8,2 V, ma sát và hằng số thời gian khác:

- Đi thẳng 30 và 100 cm, tốc độ 10, 30, 50, 80, 100 (230 lượt): sai tối đa 0,43 cm và 0,34 cm, không bánh nào lùi, không có duty ngược.
- Sau 3 giây chạy, tốc độ bánh dao động tối đa 5% tốc độ đặt.
- Quay bằng cảm biến góc: trong 138 lượt có một lượt 180 độ lệch 2,1 độ (mức ±2), ở trễ 60 ms, `gain` −20%. Bản cũ cũng thỉnh thoảng lệch quá 2 độ trên mô hình (3 trên 966 lượt, bản mới 5 trên 966, lớn nhất 2,4 độ).
- Tốc độ 1 và 2: ở trễ tới 30 ms bánh đứng dưới 1 giây. Ở trễ 60 ms tốc độ 2 đứng 1,1 giây (**không đạt Q18, bản cũ cũng vậy**; phần xung không sửa lần này).

**Quay êm (24/12, `tests/sim_turn.py`, chỉ mô phỏng, chưa chạy trên robot).** Mô hình robot 24/12 (`robot24`, khớp theo trace ĐI THẲNG; lúc quay lốp chà ngang sàn chưa có trong mô hình) với `tau_brake` 0,08 giây (giả định), trễ 0, 30, 60 ms, `gain` ±20%, pin 6,8 và 8,2 V, tốc độ 20, 30, 50, 80, góc 30, 90, 180, 360, phải rồi trái: 576 lượt. "Vượt" là phần quá đích xa nhất, "lùi" là phần quay ngược lại từ chỗ xa nhất, "đợt điện" là số đoạn có điện sau 70% góc, "gia tốc" là gia tốc góc lớn nhất của robot sau 70% góc (cửa sổ 30 ms).

| | Trước (xung chốt hai chiều) | Quay êm |
|---|---|---|
| Lượt không đạt (vượt hay lùi quá 1 độ, quay ngược bánh, sai ngoài Q18) | 489/576 | 4/576 (đều ở trễ 60 ms, `gain` +20%, 8,2 V; một lượt 180 độ sai 2,3 độ) |
| Vượt đích lớn nhất | 11,0 độ | 2,3 độ (ngoài 4 lượt trên: 0,8) |
| Lùi lại lớn nhất | 33,6 độ | 0 |
| Đợt điện sau 70% góc, trung bình | 3,2 | 1,3 |
| Gia tốc góc lớn nhất sau 70% góc | 1.833 độ/giây² | 1.203 độ/giây² |
| Thời gian ở tốc độ 50: 30 / 90 / 180 / 360 độ | 2,5 / 2,4 / 2,8 / 3,0 giây | 1,4 / 2,0 / 2,7 / 3,7 giây |

Thêm các biến thể mô hình lúc quay (tác dụng phanh 0,03 / 0,08 / 0,15 giây, thân robot theo bánh trễ 0,03 / 0,08 giây, lốp chà thêm 0 / 10 / 20% ma sát, bánh thả trôi tắt dần 0,3 / 0,6 giây; 4.608 lượt): trước 2.123 lượt không đạt, nay 91 (đều chỉ vượt 1 đến 2,5 độ, không lượt nào lùi lại). Biến thể khớp nhất với số đo robot 21/12 (90 độ tốc độ 50 mất 1,2 đến 1,3 giây, `lead` học được 0,05 đến 0,06 giây) là thân robot trễ 0,03 giây: ở đó quay êm **chậm hơn** bản cũ, 90 độ 2,2 so với 1,3 giây, 360 độ 3,8 so với 2,5 giây, vì giảm tốc sớm và 8 độ cuối đi chậm. Trên robot cần đo lại thời gian, góc vượt, và nếu quá chậm thì tăng `turn_decel`, giảm `turn_pred_s`, `turn_end_deg`. Quay theo encoder khi gyro hỏng không đổi (`t_encoder_turns_stop`).

**Dừng êm (24/12, `tests/sim_drive.py`, 12 bài mới, chỉ mô phỏng).** Mô hình robot 24/12 với `tau_brake` 0,08 giây (giả định), trễ 0 đến 60 ms, `gain` ±20%, pin 6,8 và 8,2 V, ma sát và `tau` khác, tốc độ 10, 30, 50, 80, 100. Gia tốc hãm là mức giảm lớn nhất của tốc độ bánh trung bình giữa hai cửa sổ liên tiếp 75 ms. "Trôi" là quãng robot đi thêm từ lúc hết giờ hay gọi `stop()` tới khi đứng; "hơn phanh gấp" là chênh với `soft_stop` 0 trên cùng robot.

| Tốc độ | Hãm lớn nhất, phanh gấp → mới (độ/giây²) | Trôi, phanh gấp → mới, robot danh định (cm) | Trôi tệ nhất ma trận (cm) | Hướng lệch hơn phanh gấp, tệ nhất (độ) |
|---|---|---|---|---|
| 10 | 1.321 → 1.326 (không giảm êm: dưới `soft_dps`) | 0,2 → 0,2 | 0,5 | 0 |
| 30 | 3.578 → 1.153 | 0,9 → 4,6 | 5,7 (hơn phanh gấp 4,9) | 1,4 |
| 50 | 5.368 → 1.192 | 1,9 → 11,1 | 13,3 (hơn 11,7) | 3,9 |
| 80 | 7.929 → 3.961 | 3,4 → 12,1 | 14,6 (hơn 11,0) | 2,9 |
| 100 | 9.549 → 6.910 | 4,5 → 11,3 | 14,6 (hơn 9,2) | 1,0 |

Hãm lớn nhất tệ nhất ma trận: 1.519 (tốc độ 10), 1.763, 1.613, 5.131, 8.058 (tốc độ 100). Tốc độ 80 và 100 hãm gắt hơn vì giới hạn quãng trôi. Không bánh nào lùi (0 độ ở mọi trường hợp).

| Bài | Kiểm | Kết quả |
|---|---|---|
| `t_soft_stop_time` | `move_time` (tiến, lùi) và `stop()` sau `move`, ma trận trên: hãm ≤ 2.000 (tốc độ ≤ 50), 6.000 (80), 8.500 (100); trôi ≤ 15 cm; hơn phanh gấp ≤ 5 cm (30), 14 cm (50); hướng lệch hơn phanh gấp ≤ 2 độ; bánh không lùi quá 3 độ, bánh tắt | đạt, trừ **7 trường hợp hướng lệch hơn mức 2 độ** (lớn nhất 3,9 độ), liệt kê trong `KNOWN_HEADING`, mức giữ nguyên: tốc độ 50 và 80, nhiều nhất ở robot xa mô hình (trễ 60 ms, `gain` 0,8, động cơ chậm `tau` 0,4); robot mô hình gốc (trễ 10 ms) lệch hơn 2,6 độ ở tốc độ 80 |
| `t_soft_stop_cm` | đi 30 và 100 cm (230 lượt): hãm ≤ 1.700 độ/giây², cộng mọi điều kiện của `t_robots_straight` | đạt. Hãm tối đa theo tốc độ 10 đến 100: 958, 1.135, 1.213, 1.570, 1.570. `main`: tối đa 2.054, hỏng 11 trong 230 lượt |
| `t_soft_stop_switch` | `soft_stop` 0 trả lại phanh gấp; tốc độ 10 và quay tại chỗ không đổi | đạt |
| `t_soft_stop_cut` | `stop_now()`, lệnh mới, `stop()` từ task khác, hai `stop()` cùng lúc giữa lúc giảm | bánh tắt ngay; lệnh cũ trả `False`; `stop()` xong sau khoảng 0,6 giây |
| `t_soft_stop_retarget` | `move()` mới giữa lúc `stop()` giảm; `set_wheels(60, 40)` rồi `stop()` | robot chạy tiếp theo lệnh mới; tỉ lệ hai bánh 1,62 (đặt 1,5) |
| `t_soft_stop_i2c` | một lần ghi duty lỗi giữa lúc giảm | bánh tắt ngay, lệnh trả `False`, `last_result` `i2c` |
| `t_soft_stop_blocked` | chặn bánh trái hay phải giữa lúc giảm | lệnh vẫn xong, bánh tắt |
| `t_soft_stop_tracks` | góc bánh và hướng của thư viện bám mô hình trong lúc giảm | bánh lệch tối đa 4 độ, hướng 0,1 độ, quãng lệch 0,0 cm |
| `t_soft_stop_idle` | `stop()` lúc đứng, `stop()` trong 150 ms phanh của lệnh trước, `set_wheels(0, 0)` | bánh không bao giờ chạy lại; `set_wheels(0, 0)` vẫn phanh gấp |
| `t_soft_stop_distance` | `stop()` từ task khác lúc `move_distance` đang chạy | lệnh bị cắt, trôi 4,6 / 11,1 / 11,3 cm ở tốc độ 30 / 50 / 100 (phanh gấp 0,6 / 1,3 / 3,3) |
| `t_soft_stop_same_move` | `stop()` rồi `move()` cùng tốc độ hay tốc độ khác từ task khác, ở 11 thời điểm (kể cả ngay sau `stop()` và trong 150 ms phanh) | 22 lượt: robot luôn chạy theo lệnh mới |
| `t_soft_stop_cancelled` | task của lệnh bị huỷ trước hay giữa `stop()` | `stop()` phanh sau khoảng 100 ms, trôi 4,6 và 6,9 cm (trước khi sửa: chờ 3 giây, trôi hơn 1 m) |

Quét thêm khi review (cùng ma trận, tốc độ 20, 40, 60, 70, 90 của `move_time`; 40, 60, 80 của `stop()`; 50, 80 khi lùi; không nằm trong bộ test): trôi tệ nhất 14,7 cm, không bánh nào lùi, hướng lệch hơn phanh gấp tối đa **5,2 độ** (tốc độ 60, động cơ chậm `tau` 0,4), 4,6 độ ở tốc độ 70, 3,0 độ ở tốc độ 40.

Trên `main` (0ac650c): `t_soft_stop_time` hỏng 112 trường hợp, `t_soft_stop_cm` 11 trên 230 lượt, `t_soft_stop_switch` và `t_soft_stop_distance` hỏng; năm bài còn lại cần `_slowing` nên không chạy được. Mức Q18 không đổi. Bài cũ phải đổi vì hành vi đổi có chủ ý: `t_robots_straight` và `t_robots_backward` tính cửa sổ "tốc độ đều" theo `end_decel` (đoạn giảm tốc cuối của `move_distance` dài hơn từ commit đổi mặc định, ngưỡng 20% giữ nguyên); `t_timed` (lệnh lâu hơn đoạn giảm, thêm lượt `soft_stop` 0 với mức cũ); `t_stop_from_other_task` (lệnh và `stop()` kết thúc cùng lúc sau khi robot giảm tốc, bản `soft_stop` 0 giữ nguyên mức 60 ms); `t_smooth_low_speed` (độ lắc hướng chỉ tính lúc chạy, không tính đoạn giảm); `tests/sim_blocks.py` (quãng dừng theo cảm biến được kiểm: tối đa 5 cm xa hơn mức cũ ở tốc độ 30, 14 cm ở tốc độ 50).

**Chỗ chưa đạt, nói thẳng.** (1) Hướng robot lệch hơn phanh gấp quá 2 độ ở 7 trường hợp của bộ test, tốc độ 50 và 80, tối đa 3,9 độ (robot mô hình gốc ở tốc độ 80: 2,6 độ); ở tốc độ 60 ngoài bộ test tới 5,2 độ. Nguyên nhân: lúc duty về 0 hai động cơ ma sát khác nhau trôi không đều, gyro chưa kịp sửa. (2) Hãm lớn nhất ở tốc độ 30 và 50 là 1.763 và 1.613, nằm dưới 2.000; tốc độ 80 và 100 gắt hơn (5.131 và 8.058) vì giới hạn trôi 15 cm, gần mức phanh gấp (7.929 và 9.549). (3) Trôi tối đa 5 cm (tốc độ 30) và 14 cm (tốc độ 50) theo mức đã đồng ý nằm sát giới hạn ở tốc độ 30 (4,9 trên 5,0 ở robot tệ nhất). (4) Chưa chạy trên robot.

## Nhóm kiểm tra phần cứng (debug, 24/12)

Thắng yêu cầu 24/12: "Để quay bánh theo số vòng. (robot không di chuyển). Xem số pin". Hiểu là robot được **kê bánh khỏi mặt bàn**: khối chỉ quay bánh, không lái robot, nên không giữ hướng bằng gyro. Kiểm trên mô phỏng (`tests/sim_debug.py`); `turn_wheel` đã chạy trên robot 24/12 ở tốc độ 30, 5 và 10 vòng (`docs/gearbox.md` mục 2).

**`turn_wheel(wheel, direction, revolutions, speed=30)`.** Đánh dấu một vạch trên bánh, cho quay N vòng, xem vạch có về đúng chỗ. 1 vòng = `TICKS_PER_REV` (1.092) xung của encoder bánh đó. Số vòng lẻ được (0,5); trị âm lấy trị tuyệt đối; 0 vòng hay tốc độ 0 thì trả về ngay, không cắt lệnh đang chạy. Bánh không chọn được thả (không cấp điện, không phanh), kể cả khi lệnh trước đang cho nó quay. "Cả hai" quay cùng chiều, chung một tiến độ, mỗi bánh đo và dừng theo encoder riêng.

- **Vòng điều khiển** là vòng đi thẳng sẵn có (`_run_wheels`), không giữ hướng, bỏ bánh không chọn.
- **Dừng:** giữ bánh ở tham chiếu đứng yên thì nó lắc ±15 độ, nên bánh được **phanh ngay khi tới vạch**. Tham chiếu chậm xuống `v_min` (30 độ/giây) từ 45 độ trước vạch cho bánh bò tới, rồi chạy tiếp quá vạch (tối đa 60 độ) để bánh dừng non vẫn được đẩy, hay bị báo chặn sau 2 giây. Vì bò đoạn cuối, lệnh lâu hơn thời gian tính theo tốc độ khoảng 1,5 giây.
- **Không cộng dồn sai số:** lần gọi sau mà bánh còn trong 6 độ quanh chỗ lần trước phải tới thì tính từ chỗ đó. Bánh bị xoay tay hơn 6 độ, hay lệnh khác đã quay nó, thì tính từ chỗ đang đứng.
- **Không tính là đi:** số vòng quay **không cộng vào `distance()`**, kể cả khi bị cắt giữa chừng. Không có gyro thì `angle()` cũng không đổi (có gyro thì góc vẫn theo gyro, xoay robot trên tay vẫn đếm). Lệnh đi thẳng kế tiếp lấy hướng hiện tại làm mốc, không lái về hướng cũ.
- **In ra terminal** khi xong, mỗi bánh một dòng, số đo thật từ encoder: `VisionBot: bánh trái quay 10.00 vòng (10920 xung)`. Số dương là đúng chiều đã lệnh. Lệch hơn 5 độ thì thêm `bánh trái còn lệch ... độ`.
- **Bảo vệ như lệnh khác:** tự khởi tạo, `stop()` và nút Dừng của app, lệnh mới thay lệnh cũ, bánh chặn 2 giây (chỉ xét bánh đã chọn), hết giờ, mất I2C, `last_result`.

Sai số dừng trên mô phỏng sau 10 vòng, tốc độ 5, 30, 100 (sáu mô hình: có và không tải, pin yếu, ma sát dính; tính cả phần trôi 1 giây sau lệnh): tệ nhất 3,2 độ (không tải, tốc độ 100), còn lại dưới 1,6 độ. Robot thật trôi sau khi phanh bao nhiêu thì chưa đo.

**Chốt `TICKS_PER_REV` (đo trên robot 24/12):** với số cũ 1.152, sau 10 vòng vạch đi dư khoảng 205 độ. Số đúng là khoảng 1.092 (`docs/gearbox.md` mục 2). Terminal luôn in đúng số vòng lệnh dù số này sai, nên phải nhìn vạch.

**`battery()`.** Đọc điện áp từ mạch MDV2, không cần `setup()` (như các khối cảm biến). Dưới 6,5 V là yếu; gần 0 là chưa bật công tắc pin. Mạch động cơ không trả lời thì trả -1 và in nhắc một lần, không ném lỗi. Không đổi ra phần trăm vì chưa có đường cong xả.

## Câu kĩ thuật tự chốt

| Câu | Chốt | Lí do |
|---|---|---|
| Tên file, tên hàm | `vbot.py`, `vbot_mdv2.py`, `vbot_imu.py`; đối tượng `robot`; hướng là chuỗi `'forward'`, `'backward'`, `'left'`, `'right'` | Không trùng tên file của Thuận; dùng chuỗi thay hằng để `from vbot import *` không đè hằng `DIR_FW`... của thư viện khác |
| Đọc cảm biến góc | Đọc thẳng gyro Z và tích phân (hình thang), không dùng `angle_sensor.py` + `mpu6050.py` của Thuận | Q3 lấy nền là cách quay đo 14/10 trong `main_ble.py` (đọc thẳng thanh ghi); `angle_sensor.py` (Madgwick) cập nhật khoảng 30 ms một lần, xoay lố 2,4 đến 5,2 độ (`motion-control.md`, mục 7); `mpu6050.py` nuốt lỗi I2C và trả số cũ, làm khó phát hiện cảm biến hỏng. **Cần Thắng xác nhận** vì Q1 ghi "dùng lại driver cảm biến góc của Thuận"; driver động cơ thì dùng lại nguyên bản |
| Chiều góc | Quay phải (chiều kim đồng hồ) là dương | Giống la bàn; bài "quay phải 90, in góc" ra 90 |
| Số âm cho cm, độ, giây | Lấy trị tuyệt đối, như tốc độ | Hướng đã chọn trong danh sách thả xuống; giống luật tốc độ ở Q15 |
| Tốc độ 0, quãng 0 | Trả `True` ngay, không chạy | Tránh lệnh không bao giờ xong |
| Lệnh bị cắt | Trả `False`, không ném lỗi | Ném lỗi sẽ giết luôn task của HS (vòng lặp mãi mãi) |
| Đường kính bánh | 65 mm, khoảng cách bánh 116,6 mm | Đo 29/11 (`motion-control.md`). `main_ble.py` dùng 80 mm thì webcam đo ngắn hơn encoder 20 đến 30% (`handoff-2026-10-28.md`), khớp với tỉ lệ 65/80 |
| Hệ số giữ hướng | P 1, I 3 (độ bánh mỗi độ robot; I 2 trước 22/12) | `main_ble.py` dùng P 4 không I; trong mô phỏng P 4 dao động ±5 độ vì lệch 1,79 độ bánh đã đủ quay robot 1 độ. Chỉnh lại trên robot bằng `set kh ...` |
| Lưu tham số học được | Chưa lưu (`turn_ratio`, `lead` mất khi khởi động lại) | Câu "lưu tham số vào bộ nhớ" để bước sau, khi có số đo nhiều robot |
| Nạp thử vào RAM | Gộp `vbot_mdv2.py` + `vbot_imu.py` + `vbot.py` + `robot_bench.py` thành một script, bỏ chú thích (48 KB), chạy qua raw REPL | Không ghi file nào lên robot, `main.py` giữ nguyên; tắt robot là mất |

## Tham số

Ở `robot.p` (dict), đổi được lúc chạy (bench: `set <tên> <giá trị>`). Các số đầu lấy từ robot thật; số tinh chỉnh trên mô phỏng thì chỉ là điểm bắt đầu.

| Tên | Mặc định | Nguồn |
|---|---|---|
| `dead_left`, `dead_right` | 28, 26 (%) | Sàn cần 30 đến 35% mới nhúc (13/10, 29/11); `fix/motion-control` dùng 26/28 kèm bù thuận |
| `kv`, `kp` | 0,03 %/(độ/giây), 0,5 %/độ | `main_ble.py` (KV, KP) |
| `boost_rate`, `boost_max` | 40 %/giây, 50% | Mô phỏng. Từ 22/12 `boost_rate` chỉ dùng khi `smooth` 0 và khi giữ chỗ cuối lệnh |
| `smooth` | 1 | 22/12: 0 là bộ điều khiển trước 22/12, để so trên robot |
| `pulse_dps`, `pulse_ms`, `pulse_on_ms` | 70 độ bánh/giây, 100 ms, 30 ms | Mô phỏng ma sát Stribeck (`tests/sim_smooth.py`); `pulse_on_ms` 30 theo robot 21/12 |
| `pulse_up`, `pulse_down`, `pulse_floor`, `pulse_min`, `pulse_cut`, `pulse_stretch` | 2%, 1%, 10%, 0,3 độ, 0,5 độ, 3 | Mô phỏng |
| `run_left`, `run_right`, `gain_left`, `gain_right` | 9%, 15%, 28, 33 độ/giây/% | Khớp hai trace robot 24/12 (80 cm tốc độ 30, pin 7,8 V); 29/11 (35% → 690, 40% → 828 độ/giây) cũng khớp. Mô hình khớp được: `run` 6 đến 12%, `gain` 26, 31; lấy `run` cao hơn để sàn ma sát lớn vẫn bù kịp |
| `kp_run`, `kd_run`, `boost_ki`, `boost_min` | 0,35 %/độ, 0,05 %/(độ/giây), 0,22 %/(độ × giây), 20% | Mô phỏng (`tests/sim_drive.py`, `tests/sim_motion.py`) |
| `run_dps`, `kick_rate`, `kick_max` | 60 độ/giây, 30 %/giây, 20% | Mô phỏng |
| `duty_slew` | 400 %/giây | 22/12, an toàn; mô phỏng gần như không đổi từ 200 tới 10.000 |
| `duty_fine` | 1 | 22/12 |
| `log_ms` | 50 ms | Chu kì mẫu của `robot.log` (lệnh bench `trace`) |
| `accel`, `decel`, `v_min` | 1.200 độ/giây², 30 độ/giây | Mô phỏng (`main_ble.py`: 1.000/500, 25). `decel`, `v_min` dùng cho quay bánh (`turn_wheel`) |
| `v_end`, `end_deg`, `end_decel`, `coast_s` | 75 độ/giây, 25 độ, 300 độ/giây², 0,08 giây | 24/12: ba số đầu thử trên robot ở tốc độ 30 (trước đó 100, 45, 600, mô phỏng); `coast_s` chờ đo trên robot |
| `soft_stop`, `soft_dps`, `soft_decel`, `soft_deg`, `soft_lag`, `soft_ff`, `soft_wait_ms` | 1, 130 độ/giây, 950 độ/giây², 300 độ, 0,18 giây, 0,17 giây, 25 ms | 24/12: dừng êm của `move_time` và `stop()`; chỉnh trên mô phỏng (`tests/sim_drive.py`), chưa thử trên robot; 130 là ngưỡng của bản thử giảm điện |
| `kh`, `kh_i`, `kh_max`, `kh_i_max` | 1, 3, 60 độ bánh, 30 độ × giây | Mô phỏng; 22/12 nâng I và các giới hạn theo số đo lùi 21/12 (trước: 1, 2, 30, 5) |
| `turn_sync` | 20 độ bánh | 22/12, phải lớn hơn ngưỡng 15 độ của phát hiện bánh bị chặn |
| `turn_lead` | 10 độ bánh | 24/12, mô phỏng (`tests/sim_motion.py` `t_turn_axle_stays`, `tests/sim_drive.py` `t_robots_turns`) |
| `gyro_scale` | 1 | 22/12, chờ đo bằng camera |
| `stall_ms` | 2.000 ms | Q3 (thời gian tối đa), giống `fix/motion-control` |
| `turn_ratio` | 2,74 (tự học) | `main_ble.py` QK 2,5 với bánh 80 mm; đổi sang 65 mm và trượt 1,5 lần ra 2,6 (độ bánh theo 1.152 xung/vòng); 24/12 nhân 1152/1092, số xung mỗi độ robot giữ nguyên |
| `turn_decel`, `turn_min_dps`, `turn_end_deg`, `turn_pred_s`, `turn_ref_s`, `overspeed` | 150 độ/giây², 30 độ/giây, 8 độ, 0,4 giây, 0,1 giây, 60 độ/giây | 24/12, quay êm, chỉnh trên mô phỏng (`tests/sim_turn.py`), chưa thử trên robot (trước: `turn_decel` 250, `turn_min_dps` 15, `overspeed` 15 theo `main_ble.py`) |
| `lead` | 0,15 giây (tự học) | 24/12, cao để lần đầu dừng thiếu; robot 21/12 học được 0,05 đến 0,06 (trước 0,06 theo `fix/motion-control`) |
| `creep_duty`, `creep_rate`, `nudge_duty_max`, `nudges` | 15%, 40%/giây, 70%, 3 lần | 24/12, đẩy tiếp cùng chiều, mô phỏng (thay xung chốt `nudge_*` 35%, 30 + 15 ms/độ, 8 xung của `main_ble.py`) |
| `tol` | 1 độ | Q3 |

## Kiểm khi chưa có robot (21/12/2026)

**`mpy-cross` 1.26.1 (mpy v6.3, cùng bản MicroPython trên robot):** `vbot.py`, `vbot_mdv2.py`, `vbot_imu.py`, `tools/robot_bench.py` và bản gộp 48.491 byte đều dịch được. Lệnh:

```bash
uv venv .venv && VIRTUAL_ENV=.venv uv pip install "mpy-cross==1.26.*" bleak
for f in vbot.py vbot_mdv2.py vbot_imu.py tools/robot_bench.py; do .venv/bin/mpy-cross -o /dev/shm/x.mpy $f; done
python3 tools/vbot_link.py bundle > /dev/shm/bundle.py && .venv/bin/mpy-cross -o /dev/shm/bundle.mpy /dev/shm/bundle.py
```

**Mô phỏng logic** (`nice -n 10 python3 tests/sim_motion.py`, khoảng 1 giây): giả driver, encoder (1.092 xung/vòng), gyro (nhiễu, lệch 37 LSB) bằng mô hình thô: ma sát nghỉ 31/29%, bánh trái mạnh hơn 10%, quay tại chỗ trượt (2,4 độ bánh mỗi độ robot), quán tính robot. Đồng hồ ảo: thời gian chỉ chạy khi mọi task ngủ, cộng 0,4 ms mỗi lần đọc ghi I2C, nên kết quả lặp lại được, không phụ thuộc tải máy. **27/27 bài đạt** (24/12) (thêm `t_smooth_low_speed`, `t_slip_is_not_gyro_fault`, `t_heading_hold_drift`, `t_turn_axle_stays` ngày 22/12; 19 bài dưới đây, cộng 3 bài thêm sau review 21/12: `t_repeated_continuous` gọi `move` mỗi 25 ms đi 59,5 cm trong 2 giây so với 59,1 cm khi gọi một lần, `set_wheels` xen kẽ mỗi 50 ms đi 40,8 cm; `t_i2c_write_error` một lần ghi lỗi thì lệnh trả `False`; `t_restart_without_reset`):

| Bài | Kiểm | Kết quả trên mô hình |
|---|---|---|
| `t_setup_and_auto_init` | gọi lệnh khi chưa khởi tạo: in nhắc, tự khởi tạo, lệch gyro đúng | đạt |
| `t_calib_restarts_when_moved` | lắc robot lúc hiệu chỉnh: in nhắc, hiệu chỉnh lại | đạt |
| `t_forward_30`, `t_backward_20` | đi đúng quãng, nhả động cơ | 30,02 cm |
| `t_distance_measured_wheel` (24/12) | bánh giả 1.092 xung/vòng, đi 80 cm | 79,9 cm (nếu dùng 1.152 thì 84,3 cm, không đạt) |
| `t_forward_100_heading_hold` | bánh trái mạnh hơn 10%, giữ hướng | 99,99 cm, lệch ngang 0,01 cm |
| `t_turns` | phải 90, trái 180, phải 360, trái 90 | 89,4 / -179,0 / 360,6 / -91,5 độ, 1,4 đến 2,6 giây; học `turn_ratio` 2,45 (mô hình 2,4) |
| `t_turn_speed_100_slows_down` | quay 90 ở tốc độ 100 | 89,4 độ |
| `t_stop_from_other_task` | `stop()` từ task khác khi đang đi 100 cm | robot giảm tốc rồi phanh: lệnh trả `False` cùng lúc `stop()` trả về (742 ms), xe đứng yên, nhả; với `soft_stop` 0: `False` trong 60 ms như trước |
| `t_new_command_replaces` | `move` rồi `turn_angle`; hai lệnh chờ từ hai task | task chạy mãi tự thoát; lệnh trước trả `False`, lệnh sau chạy |
| `t_timed` | tới 1 giây, quay trái 1 giây | tới: 1.739 ms (gồm đoạn giảm tốc 0,6 giây và 150 ms phanh); khi `soft_stop` 0: 1.156 ms (150 ms phanh); từ 24/12 |
| `t_wheels_and_stop` | `set_wheels`, một bánh 0, kẹp ±100 | đạt |
| `t_low_speed` | tốc độ 1, 2 trong 4 giây; tốc độ 10 ở pin 80% | bánh đứng lâu nhất 618 ms (tốc độ 1), 360 ms (tốc độ 2); tốc độ 10 lệch 0%. Từ 22/12: 309 ms, 155 ms |
| `t_smooth_low_speed` (22/12) | mô hình dính rồi trượt (ma sát Stribeck), pin đầy và pin yếu: tốc độ 1, 2 đứng dưới 400 ms (bench dưới 500 ms); tốc độ 50 hướng lắc dưới 1,5 độ | 252/178 ms, 166/80 ms; lắc 0,07 độ (pin yếu 240/217 ms, 166/161 ms, 0,14 độ; 22/12 bản thứ hai, xung 30 ms). Bộ điều khiển cũ (`smooth` 0) không đạt: 732/635 ms |
| `t_blocked_wheel` | chặn bánh trái khi đi; chặn bánh phải rồi cả hai khi quay | dừng sau 2.289 ms, in lí do |
| `t_gyro_fault` | `frozen`, `jumpy`, `weak`, không có gyro | chuyển sang encoder, in cảnh báo; quay 96,6 đến 96,8 độ (đích 90), không gyro 103,0 độ (`turn_ratio` mặc định 2,74, mô hình 2,4; 24/12) |
| `t_clamp_and_abs` | tốc độ -50, 150; cm, độ âm; hướng sai | đạt |
| `t_readings` | đọc quãng đường, góc, đặt lại; góc không trôi khi đứng yên 3 giây | đạt |
| `t_square_closes` | vuông 30 cm, 4 lần quay phải 90 | về lệch (0,14; -0,13) cm, hướng 0,5 độ |
| `t_i2c_lost` | mất driver 0,5 giây giữa lệnh | lệnh kết thúc, không treo |
| `t_low_battery` | pin 75%, ma sát nghỉ 36/34% | 30,04 cm; 90,06 độ; tốc độ 1 bánh đứng lâu nhất 823 ms |

Mô hình không thay được robot: số trên chỉ cho biết logic đúng (dừng, thay lệnh, hết giờ, bị chặn, chuyển sang encoder), không dùng để kết luận Q18.

**Chạy thử bộ đo** (`nice -n 10 python3 tests/sim_bench.py`): `run_tests.py` nói chuyện với `robot_bench.py` chạy trên mô phỏng, BLE và người đo được giả. 31 dòng CSV đúng số phép đo của Q17; cột Q18 ra "đạt" hay "KHÔNG ĐẠT" đúng theo số gõ vào; hai lần chặn bánh ra `blocked_left`, `blocked_right`; ba kiểu giả hỏng ra `gyro_ok=0`.

**BLE trên máy chủ:** `tools/vbot_link.py scan` chạy được trên Linux (bleak 1.x, BlueZ). Ngày 21/12 đã nạp bản gộp vào RAM robot qua BLE (khoảng 6 phút) và qua USB-C bằng `mpremote` (khoảng 2 giây), không gặp `MemoryError`.

## Thử trên robot

### Chuẩn bị

- Máy Linux hay Windows có Bluetooth, Python 3.9 trở lên, `pip install bleak` (máy chủ đã có sẵn trong `.venv` của repo: `.venv/bin/python`).
- Robot sạc đầy (khoảng 8 V), bật nguồn, đặt gần máy (dưới 3 m). Đóng app OhStem nếu app đang nối với robot (mỗi lúc chỉ một máy nối được).
- Sàn phẳng, chỗ trống dài ít nhất 1,3 m cho phép đi 100 cm. Xa đường ron gạch khi quay (bánh đa hướng hay kẹt ở ron, `rnd/README.md`).
- Dụng cụ: thước dài 1 m trở lên, thước đo góc, băng dính, một sợi chỉ hay thước thẳng dài để đo lệch ngang.

### Lệnh

```bash
python tools/run_tests.py                     # hỏi pin đầy hay yếu, chạy đủ 5 phần
python tools/run_tests.py --battery low       # lần đo khi pin còn khoảng 6,8 V
python tools/run_tests.py --only turn         # chỉ một phần: speed, straight, turn, block, fault
python tools/run_tests.py --no-load --only fault   # robot đang chạy bench từ lần trước, không nạp lại
```

Trên Windows thay `python` bằng `py` nếu cần. Script quét robot tên bắt đầu `ohstem`; thấy nhiều robot thì hỏi chọn. Nạp mất khoảng nửa phút đến vài phút tuỳ MTU BLE; robot báo `bench=ready` là xong. Lệnh lẻ ngoài bộ đo (chỉnh tham số, thử lại một lệnh):

```bash
python tools/vbot_link.py cmd "params" "set kh 2" "fwd 30 50" "turn right 90 50"
```

### Cách đo

Script in việc cần làm trước mỗi phép đo, chờ Enter (gõ `s` bỏ qua, `q` dừng), chạy, in số robot tự đo, rồi hỏi số đo bằng thước (Enter nếu không đo; gõ được dấu phẩy, ví dụ `30,5`).

| Phần | Phép đo (Q17) | Thắng làm | Nhập |
|---|---|---|---|
| `speed` | tốc độ 1 (5 giây), 2 (5 giây), 10 (3 giây), 50 (1,5 giây), 100 (1 giây), đi tới | Dán vạch băng dính dưới trục bánh, trước mặt trống theo số script in. Với tốc độ 1 và 2, nhìn hai bánh có quay suốt không | quãng đường từ vạch tới trục bánh (cm); ghi chú nếu có bánh đứng |
| `straight` | tới 30 cm × 3, tới 100 cm × 3, tốc độ 50 | Đặt trục bánh trên vạch xuất phát. Với 100 cm, căng chỉ (hay đặt thước) dọc hướng robot từ tâm trục bánh | quãng đường (cm); với 100 cm thêm lệch ngang của tâm trục bánh (cm, lệch phải dương) |
| `turn` | 90, 180, 360 độ, mỗi góc 5 lần, xen kẽ phải và trái, tốc độ 50 | Trước mỗi lần dán đoạn băng dính dọc cạnh thân robot làm vạch hướng ban đầu; sau khi quay đặt thước đo góc ở tâm trục bánh | góc đo được (độ); với 360 nhập lệch so với vạch (quá là dương) |
| `block` | chặn bánh trái, rồi bánh phải | Giữ chặt bánh bằng tay suốt lần chạy | robot có in lí do và nhả bánh không |
| `fault` | giả gyro hỏng: `frozen`, `weak`, `jumpy`, mỗi kiểu quay phải 90 | Dán vạch hướng như phần quay; sau mỗi kiểu để robot đứng yên cho hiệu chỉnh lại | góc đo được; robot có in cảnh báo không |

Chạy hai lượt: pin đầy (`--battery full`) và pin yếu (`--battery low`, khoảng 6,8 V). Script đọc điện áp và nhắc nếu số không khớp nhãn.

### Mức Q18 để đối chiếu

Script tự chấm cột `q18_pass` khi có số đo bằng thước (tốc độ 1, 2, 10 chấm theo encoder vì thước không đo được thời gian đứng yên).

| Phép đo | Mức đạt |
|---|---|
| Đi thẳng 30 cm | sai ±1 cm |
| Đi thẳng 100 cm | sai ±2 cm, lệch ngang tối đa 3 cm |
| Quay 90° và 180° | sai cuối ±2° (không giới hạn thời gian) |
| Quay 360° | sai ±3° |
| Tốc độ 1 và 2 | cả hai bánh đều quay, không bánh nào đứng yên quá 1 giây |
| Tốc độ 10 | lệch tốc độ tối đa 20% |
| Pin yếu so với pin đầy | cùng lệnh, kết quả chênh nhau không quá các mức trên |

### File kết quả

`results/q17_<ngày>_<giờ>_<full|low>.csv` (UTF-8 có BOM, Excel mở đúng tiếng Việt), mỗi phép đo một dòng, ghi ngay sau khi nhập nên dừng giữa chừng vẫn giữ các dòng đã đo. Cột chính: `battery_v`, `test`, `rep`, `command`, `robot_result`, `robot_ms`, `robot_dist_cm` (encoder), `robot_angle_deg` (gyro), `wheel_l_deg`, `wheel_r_deg`, `gyro_ok`, `still_l_ms`, `still_r_ms` (bánh đứng yên lâu nhất), `dev_l_pct`, `dev_r_pct` (lệch tốc độ theo encoder), `ruler`, `ruler_lateral_cm`, `q18_limit`, `q18_pass`, `note`; với `--camera` thêm `ruler_source` (`camera` hay `ruler`), `camera_forward_cm`, `camera_lateral_cm` (phải dương), `camera_heading_deg` (phải dương, cùng dấu `robot_angle_deg`), `camera_marker_err_pct`, `camera_note`, `video`. Thư mục `results/` không đưa vào git (`.gitignore`): đo xong thì gửi file CSV (và video cần xem) cho Claude kiểm số.

### Đo bằng camera (`--camera`)

Webcam ANYKA trên máy chủ nhìn xuống ô băng dính 60 cm. `cam_live.py` (repo vision-bot, `demo/chay-that/`) giữ webcam và phát ảnh gốc 1920×1080 ở `http://127.0.0.1:8765/anh.jpg`. `tools/camera.py` (cần `opencv-python-headless`, `numpy`) định vị marker ArUco mã 7 trên nóc robot, ra toạ độ trục bánh và hướng.

```bash
python tools/camera.py calibrate anh.jpg TLx,TLy TRx,TRy BRx,BRy BLx,BLy   # một lần, mỗi khi webcam xê dịch
python tools/camera.py check anh.jpg                  # cạnh marker so với 4,8 cm, cảnh báo khi lệch quá 3%
python tools/run_tests.py --camera --only speed,straight,turn
python tools/run_tests.py --camera http://may-khac:8765 --camera-calib duong/dan/calib.json
```

Hiệu chỉnh mặc định ở `results/camera_calib.json` (đổi bằng `--camera-calib` hay biến `VBOT_CAMERA_CALIB`; đọc được cả `localize_calib.json` của repo vision-bot). Mỗi lượt: chụp, định vị trước khi gửi lệnh; quay video 1280×720, 20 khung/giây, có nhãn lượt và giờ, vào `results/video/<giờ>_<phần>_<bài>_<lượt>.mp4`; robot báo xong thì chờ 0,5 giây, chụp, định vị lần nữa, quay thêm 1 giây rồi dừng video. Script in quãng tiến, lệch ngang, góc quay theo camera; câu hỏi số thước hiện sẵn số camera: Enter là lấy số camera, gõ số là thay bằng số thước, gõ `-` là để trống. Camera không trả ảnh, không thấy marker (robot ra ngoài khung, tay che) hay thiếu OpenCV, file hiệu chỉnh thì lượt đó hỏi thước như cũ. Phần `turn`: hướng camera sai tới khoảng 1,5 độ ở phía xa ô, sát mức ±2 độ của Q18, nên lượt nào sát mức thì đo lại bằng thước đo góc. Sai số và chênh lệch camera với encoder khi tiến: `docs/gearbox.md`, mục 5.

Thử không cần webcam, robot: `nice -n 10 uv run -q --with opencv-python-headless --with numpy python3 tests/sim_camera.py` (ảnh mẫu 21/12 trong `tests/data/`).

**Độ mượt** (`nice -n 10 python3 tests/sim_smooth.py [--set tên=giá_trị ...] [--check]`, 22/12): đo bánh đứng lâu nhất, độ dao động tốc độ, số lần duty bật tắt, robot lắc trái phải (`head`, `p2p`), phần trăm bước có duty âm (`neg`), chu kì lắc (`per`), ở tốc độ 1, 2, 5, 10, 20, 50. Mô hình `robot` khớp theo trace robot 21/12 (trace 24/12 cho mô hình khác, chậm và tuyến tính, xem `tests/sim_drive.py`): tốc độ = 264 × √(duty − 27,5%) (250 trước 24/12, theo độ bánh 1.152 xung/vòng; các số mô phỏng kể sau đây chạy với 250), ma sát nghỉ 30,5/30%, khối lượng robot nối hai bánh (0,18 giây khi hai bánh cùng chiều, 0,1 giây khi ngược chiều, 0,1 giây khi một bánh chạy một bánh đứng), duty tới motor trễ 10 ms, dòng motor lên trong 20 ms. Với bộ điều khiển của 080c4c9 nó tái hiện cái lắc ở tốc độ 50: chu kì 330 ms, 15,7 độ (robot 360 ms, 10,4 độ); `smooth` 0: 420 ms, 5,4 độ (robot 500 ms, 4,5 độ). Mô hình lắc nhiều hơn robot, nên bản sửa yên trên mô hình thì còn dư. `robot_low` là `robot` với pin 85%, ma sát nghỉ 33/32,5%. `--trace <file.csv>` tính cùng các số cho trace robot. Các mô hình cũ: `base` (mô hình của `sim_motion.py`), `stick` (thêm ma sát Stribeck: ma sát giảm từ 31/29% lúc đứng xuống 20% khi bánh quay trên khoảng 40 độ/giây, cho ra hiện tượng dính rồi trượt giống robot 21/12), `stick_low` (`stick` với pin 75%, ma sát nghỉ 36/34%). `--set smooth=0` chạy bộ điều khiển cũ để so.

### Lấy log từng lượt (lệnh bench `trace`, 22/12)

Sau một lệnh `fwd`, `back`, `turn`, `time`, lệnh `trace` gửi về log của lượt đó: mỗi `log_ms` (50 ms) một dòng `ms, góc bánh trái, phải, hướng, duty trái, phải`, tối đa 800 dòng, nhiều gói `KQ tr=...` mỗi gói tối đa 180 kí tự, cách nhau 40 ms, kết thúc bằng `KQ trace=end`. `tools/run_tests.py` tự lấy trace sau mỗi lượt chạy bánh và lưu `results/trace_<giờ>_<lượt>.csv` (cột `ms,left_deg,right_deg,heading_deg,duty_left,duty_right`); cột `trace_file` của CSV chính ghi tên file. Robot chạy bench cũ (chưa có `trace`) thì script báo một lần rồi bỏ trace. Muốn mẫu dày hơn: `set log_ms 10` (800 dòng thành 8 giây). Với `vbot_link.py cmd`, lệnh `trace` lưu `results/trace_<giờ>_cli<n>.csv`.

```bash
python tools/vbot_link.py cmd "set smooth 0" "time forward 5 1" "trace"   # bộ điều khiển cũ
python tools/vbot_link.py cmd "set smooth 1" "time forward 5 1" "trace"   # bộ điều khiển mới
python tools/vbot_link.py cmd "params smooth pulse_dps pulse_ms pulse_on_ms pulse_up boost_ki"
```

## Còn mở

- Chưa chạy trên robot: thông số ma sát nghỉ, tăng lực, giữ hướng, pha chốt mới đúng trên mô hình. Rủi ro lớn nhất là tốc độ 1 và 2 chạy giật (dính rồi trượt) như Q15 đã ghi; 21/12 robot đo đúng như vậy (tốc độ 1 đứng 1.220 ms), bản 22/12 chuyển sang xung đều ở tốc độ thấp, chờ đo lại.
- Thang 100 ≈ 200 RPM chốt sau lượt đo pin yếu: nếu tốc độ 100 lúc pin yếu không đạt (bánh tụt, `dev_l_pct` âm nhiều), hạ `RPM_AT_SPEED_100`. Số nguồn, ước lượng và cách đo tốc tối đa: `docs/gearbox.md`, mục 6 (phép đo tốc độ 100 trong 1 giây chưa đủ dài để đo tốc tối đa).
- Nạp bản gộp vào RAM qua raw REPL BLE: đã chạy được ngày 21/12, không gặp `MemoryError`.
- Đọc cảm biến góc: chờ Thắng xác nhận việc không dùng `angle_sensor.py` của Thuận (xem bảng câu tự chốt).
