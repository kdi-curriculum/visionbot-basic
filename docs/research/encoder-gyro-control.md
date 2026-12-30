# Cải thiện điều khiển bằng encoder và cảm biến góc

Nghiên cứu 23/12/2026, cho lệnh đi N cm, quay N độ, chạy hai bánh (không gồm dò line). Chưa sửa file thư viện nào, chưa gửi lệnh nào tới robot.

Mỗi khẳng định ghi một trong ba loại:

- **[đo]**: số ghi trên robot `ohstem-yolo-uno-ec34` ngày 21 và 22/12 (camera, trace, pin 7,3 đến 7,9 V).
- **[mô phỏng]**: chạy `tests/sim_motion.py` qua [`scripts/mo_phong.py`](scripts/mo_phong.py).
- **[suy luận]**: tính hay lập luận, chưa ai đo trực tiếp.

## Trả lời ngắn

**Còn cải thiện được, nhưng không phải bằng một thuật toán lớn hơn.** Bộ điều khiển hiện nay đã có các phần chính mà Pybricks dùng cho xe hai bánh: quãng tham chiếu chung cho hai bánh, encoder đo quãng, gyro giữ hướng, giảm tốc theo phần còn lại. So với gyro thì quay và giữ hướng đã tốt. Sai số còn lại nằm ở chỗ encoder và gyro **không nhìn thấy**:

1. **Quãng:** robot dừng lệch về phía mũi so với encoder, tới 3,5 cm ở tốc độ 50. Mức nghiệm thu Q18 là ±1 cm ở 30 cm. Đây là sai số lớn nhất, và chưa biết nguyên nhân.
2. **Tỉ lệ gyro:** robot quay thật nhiều hơn gyro báo khoảng 0,8%. Robot khác có thể lệch tới vài phần trăm.

Ba việc nên làm trước, theo thứ tự:

1. **Đo để tách nguyên nhân sai quãng** (khoảng 30 phút, không sửa code).
2. **Hiệu chỉnh gyro từng robot** và lưu vào flash (code nhỏ).
3. **Sửa sai quãng theo kết quả đo**: thử hạ `accel`, `decel` trước, vì chỉ là đổi tham số.

Bù điện áp pin: **chưa đáng làm** (mục "Không nên làm").

## Số liệu nói gì

Lặp lại các bảng: `python3 docs/research/scripts/phan_tich.py <thư mục results>`. Số gốc nằm trong `results/handoff/nghien-cuu-dieu-khien/so-lieu.txt`, `results/trace/`, `results/video/` (thư mục git bỏ qua).

**Giới hạn của camera:** quãng khoảng ±3%, hướng khoảng ±1,4 đến 1,5 độ (`docs/gearbox.md` mục 5). Chưa có số đo nào bằng thước. Mỗi ô dưới đây chỉ 1 đến 8 lượt, một robot, một sàn.

### 1. Sai quãng [đo]

"Sai" là camera trừ encoder, dương nghĩa là robot nằm lệch về phía mũi: đi tiến thì xa hơn, đi lùi thì ngắn hơn. "PR4" là bộ điều khiển sau PR #4, "cũ" là trước đó.

| Tốc độ | Chiều | Bộ điều khiển | Số lượt | Quãng encoder (cm) | Sai trung bình (cm) | Khoảng (cm) |
|---|---|---|---|---|---|---|
| 1, 2 | tiến | PR4 | 7 | 3 đến 7 | −0,4 | −0,9 đến +0,1 |
| 10 | tiến | PR4 | 4 | 19 đến 21 | +0,9 | +0,8 đến +1,0 |
| 10 | lùi | PR4 | 2 | 19 đến 20 | +0,9 | +0,7 đến +1,1 |
| 10 | lùi | cũ | 2 | 20 | +3,7 | +2,9 đến +4,6 |
| 30 | tiến / lùi | cũ | 1 / 1 | 20 | +2,3 / −0,7 | |
| 50 | tiến (`time`) | PR4 | 8 | 44 đến 46 | +3,5 | +2,9 đến +4,5 |
| 50 | tiến (`time`) | cũ | 1 | 47 | +4,1 | |
| 50 | tiến (`fwd 30`) | cũ | 3 | 30 | +3,2 | +2,8 đến +3,9 |
| 50 | lùi (`back 30`) | cũ | 3 | 30 | +2,8 | +1,3 đến +3,9 |
| 100 | tiến (`time`) | cũ | 1 | 40 | +4,5 | |

**Với code hiện tại, chưa có lượt `fwd N` hay `back N` nào ở tốc độ trên 10.** Số tốc độ 50 của PR4 là lệnh `time`, lệnh này không hứa quãng.

Các cách giải thích đã loại hay chưa loại được:

| Giả thuyết | Kết luận | Căn cứ |
|---|---|---|
| Sai đường kính bánh hay số xung mỗi vòng | Loại phần lớn | Sai tỉ lệ thì lùi phải **dài hơn** khi tiến dài hơn; đo được ngược lại. Ở tốc độ 50, quãng 30 cm sai +3,2 còn quãng 46 cm sai +3,5 (hai nhóm này khác bộ điều khiển, khác lệnh) [đo] |
| Camera sai thang đo | Loại | Lượt tiến và lùi đi cùng một đoạn sàn, cùng hướng, cùng phép đổi ảnh (`docs/gearbox.md` mục 5) [đo] |
| Robot nghiêng khác nhau sau khi tiến và sau khi lùi (marker cao 9,5 cm) | Loại | Với chuỗi tiến, lùi xen kẽ, cách này cho sai số trái dấu ở hai chiều; đo được cùng dấu [suy luận] |
| Bánh chủ động trượt khi gia tốc hướng về sau (phanh lúc tiến, khởi động lúc lùi), vì trọng lượng dồn sang bánh đa hướng phía trước | **Khớp dấu và khớp việc tăng theo tốc độ, chưa chứng minh** | Ở gia tốc đặt (0,07 g) lượng dồn tải nhỏ, nên chỉ xảy ra khi có cú phanh hay đẩy mạnh hơn mức đặt [suy luận] |
| Encoder đếm lệch theo chiều | **Chưa loại được** | Phép đẩy tay ở mục đo sẽ trả lời |
| Vải thảm có chiều | Ít khả năng | Sai số do bán kính lăn sẽ tỉ lệ với quãng [suy luận] |

Đã thử tách bằng video: **không đủ độ phân giải**. Marker mất do nhoè khi robot chạy nhanh. Bám ảnh theo mẫu thì lấp được đoạn mất, nhưng ở tốc độ 50 lệch thời gian 50 ms giữa video và trace đã là 1,7 cm, nên không biết phần sai phát sinh lúc khởi động, lúc chạy đều hay lúc phanh. Ở tốc độ 10 (khớp thời gian được), khoảng nửa phần sai xuất hiện trong lúc chạy, nửa còn lại lúc kết thúc [đo trên video, độ tin thấp].

Kiểm chéo cách bù bằng phần mềm (bỏ một lượt, đoán từ các lượt còn lại, rms sai còn lại) [đo]:

| Dữ liệu | Không bù | Bù tỉ lệ quãng | Bù hằng số | Bù theo tốc độ |
|---|---|---|---|---|
| Mọi lượt (n=35) | 2,61 cm | 2,14 | 1,80 | 1,25 |
| Chỉ PR4 (n=21) | 2,24 cm | 0,98 | 1,78 | 0,47 |

Trong nhóm PR4, tốc độ và quãng đi đôi với nhau (tốc độ 50 toàn là quãng 46 cm), nên bảng này không tự chứng minh được "theo tốc độ" đúng hơn "theo quãng".

### 2. Tỉ lệ gyro

Gyro cuối lệnh lệch đích tối đa 1,0 độ ở cả 18 lượt quay tốt [đo]. Phần sai nằm giữa gyro và góc thật:

| Góc | Số lượt | Camera trừ gyro (độ, theo chiều quay) | Tỉ lệ |
|---|---|---|---|
| 360 | 5 | +3,0 (độ lệch chuẩn 0,55) | +0,84% |
| 180 (cũ) | 5 | +2,6 (1,0) | +1,4% |
| 180 (PR4) | 3 | −0,3 (0,9) | −0,2% |
| 90 | 5 | +1,3 (0,45) | +1,4% |

Số 360 độ đáng tin nhất: robot về gần đúng hướng cũ trên ảnh nên sai số của camera triệt nhau nhiều, và góc càng lớn thì nhiễu 1,4 độ càng ít ảnh hưởng [suy luận]. Ba lượt 180 độ của PR4 không khớp, nên cần một phép kiểm độc lập (quay tay 10 vòng) trước khi chốt số.

Datasheet MPU-6050 (InvenSense PS-MPU-6000A-00, bảng "Gyroscope Specifications"): dung sai hệ số tỉ lệ ±3% ở 25°C, thêm ±2% theo nhiệt độ. ±3% là ±11 độ trên một vòng, trong khi Q18 cho ±3 độ. Robot này đang ở sát mức; robot khác có thể trượt hẳn [suy luận].

Đi thẳng: camera trừ gyro trung bình −0,02 độ, độ lệch chuẩn 0,86, lớn nhất 1,6 (n=35), tức nằm trong nhiễu camera [đo].

### 3. Ghi nhận thêm

- **Cuối lệnh đi N cm, bánh bị kéo lùi lại.** Trace tốc độ 10: encoder lùi 0,6 đến 1,1 cm sau mẫu cuối [đo, bản giữa chừng của PR #4]. Code hiện tại cũng vậy: 0,6 đến 0,85 cm [mô phỏng]. Nguyên nhân: tới đích thì tốc độ tham chiếu bằng 0, nhánh giữ vị trí (`_wheel_out_v1`) thấy bánh lố hơn 2 độ liền đẩy ngược với duty từ 26% trở lên.
- **Trục bánh trôi 1,7 đến 4,7 cm sau mỗi lần quay 180 độ** (PR4, 3 lượt) [đo trên video]. Q18 không đặt mức cho việc này; đi hình vuông sẽ lệch vị trí dù hướng đúng.

## Bảng xếp hạng cải tiến

| # | Cải tiến | Lỗi thật nó sửa | Lợi ước tính và căn cứ | Công | Rủi ro | Nghiệm thu trên robot |
|---|---|---|---|---|---|---|
| 1 | Đo tách nguyên nhân sai quãng | Sai tới 3,5 cm, chưa rõ do đâu | Không tự sửa gì; quyết định cách sửa đúng và tránh bù nhầm [đo: mục 1] | Khoảng 30 phút đo | Không | Có kết luận: encoder, hay trượt, hay code hiện tại đã đạt |
| 2 | `gyro_scale` riêng từng robot, lưu flash | Góc quay thật khác gyro 0,8% (robot này), datasheet cho phép ±3% | 360 độ: sai trung bình từ khoảng +2,7 độ xuống dưới 1 độ [suy luận từ 5 lượt] | Một hàm hiệu chỉnh và `save_config` đã có trong `vbot_sensors.py` | Quay tay đếm nhầm vòng làm sai nặng hơn: chỉ nhận số trong 0,95 đến 1,05 (Pybricks cũng từ chối số xa 360, `imu.c`) | Quay 360 độ 5 lần mỗi chiều: ±3 độ (Q18) |
| 3a | Hạ `accel`, `decel` (nếu phép đo cho thấy trượt) | Phần sai do trượt | Chưa biết; mô phỏng không có trượt nên không ước được | Đổi hai tham số | Lệnh chậm hơn: `fwd 30` tốc độ 50 thêm khoảng 0,25 giây ở mức 600 [mô phỏng] | Bảng B bên dưới: sai 30 cm trong ±1 cm |
| 3b | Bù quãng theo tốc độ (chỉ khi 3a không đủ) | Phần sai lặp lại được | Sai còn lại khoảng 0,5 cm rms trên dữ liệu PR4 [đo, n=21, cùng một robot và sàn] | Một bảng nhỏ trong `move_distance` | Đúng cho một robot, một sàn, một tải (càng kẹp hộp đổi trọng tâm). Không nên làm mặc định | Như trên, trên hai robot và hai sàn |
| 4 | Lệnh `time` hạ tốc ở cuối thay vì phanh từ tốc độ đầy | Cú phanh từ 34 cm/s | Bánh giảm tốc đỉnh từ 891 còn 141 cm/s² [mô phỏng]; lợi trên sàn chưa biết | Một dòng trong `_run_wheels` | **Đổi hành vi:** "đi 1,5 giây tốc độ 50" đi 35 cm thay vì 45 cm [mô phỏng] | Chỉ làm khi phép đo cho thấy trượt do phanh |
| 5 | Đón đầu điểm dừng của lệnh đi N cm (như `lead` khi quay) | Bánh bị kéo lùi 0,6 đến 1,1 cm ở cuối | Hết giật lùi; lợi về quãng nhỏ (encoder đang thiếu 0,3 đến 0,8 cm trên 20 cm) | Vài dòng | Đón quá thì dừng non. **Chưa thử** | Trace cuối lệnh không còn đi lùi, quãng trong ±1 cm |

### Ba ứng viên đã thử trên mô phỏng

Mô hình `robot` (khớp trace 21/12), mỗi ô 8 bộ tham số ngẫu nhiên (ma sát ±1,5%, đường cong động cơ ±8%, đáp ứng thân ±30%). Lệnh chạy: `nice -n 10 python3 docs/research/scripts/mo_phong.py end|volt|gyro`.

**Cuối lệnh** (quãng là quãng bánh lăn):

| Lệnh | Tốc độ | Biến thể | Quãng (cm) | Thời gian (ms) | Giảm tốc đỉnh (cm/s²) | Bánh lùi lại (cm) |
|---|---|---|---|---|---|---|
| `fwd 30` | 50 | hiện tại | 29,78 | 1950 | 152 | 0,83 |
| `fwd 30` | 50 | không đẩy ngược | 30,61 | 2158 | 123 | 0,00 |
| `fwd 30` | 50 | nhả thay vì phanh | 29,76 | 1950 | 152 | 0,85 |
| `fwd 30` | 50 | `accel`, `decel` 600 | 29,67 | 2191 | 148 | 0,96 |
| `time 1,5 s` | 50 | hiện tại | 44,71 | 1708 | 891 | 0 |
| `time 1,5 s` | 50 | nhả thay vì phanh | 45,69 | 1708 | 587 | 0 |
| `time 1,5 s` | 50 | hạ tốc ở cuối | 34,90 | 1708 | 141 | 0 |

**Thử mà không cải thiện:** "không đẩy ngược" hết giật lùi nhưng quãng bánh từ thiếu 0,2 cm thành lố 0,6 cm. "Nhả thay vì phanh" và `decel` 600 không đổi gì đáng kể ở lệnh đi N cm, vì lệnh đó tới đích đã chậm sẵn.

**Bù điện áp** (mô hình nhân duty với điện áp pin, nên cả ngưỡng ma sát cũng đổi theo pin):

| Pin (V) | Bù | `fwd 30` (cm) | Tốc độ 1: đứng lâu nhất (ms) | Quay 90 độ: sai lớn nhất (độ) |
|---|---|---|---|---|
| 6,6 | không | 29,93 | 390 | 1,60 |
| 6,6 | có | 29,84 | 506 | 1,79 |
| 7,3 | (mốc) | 29,88 | 382 | 1,56 |
| 8,4 | không | 29,65 | 374 | 1,99 |
| 8,4 | có | 29,88 | 465 | 1,93 |

**Hiệu chỉnh gyro bằng quay tay** (tỉ lệ thật đặt 1,0084, 16 lượt mỗi ô, căn vạch lệch ±1 độ, độ trôi gyro ±0,05 độ/giây): 2 vòng sai tối đa 0,31%; 5 vòng 0,23%; 10 vòng 0,07 đến 0,24%. Code hiện tại tích phân đúng khi chương trình đang rảnh và robot được quay nhanh hơn 2 độ/giây; chậm hơn thì phần bám độ trôi nuốt mất chuyển động.

**Mô phỏng không chứng minh được:** quãng thật trên sàn (không có trượt khi đi thẳng), độ nghiêng của gyro, nhiệt độ, tốc độ tối đa thật lúc pin yếu.

## Không nên làm

| Cách | Vì sao không, với phần cứng này |
|---|---|
| EKF, lọc Madgwick hay complementary | Chỉ cần một góc (quay quanh trục đứng) trên sàn phẳng. Không có cảm biến thứ hai đo hướng tuyệt đối (MPU-6050 không có la bàn). Sai số đang là hệ số tỉ lệ, lọc không sửa được |
| Tích phân gia tốc kế để đo quãng | Tích phân hai lần nên rất nhạy: chỉ nghiêng 0,5 độ đã giả ra 0,01 g ([Borenstein & Feng, mục 1.2](https://cs.au.dk/~ocaprani/legolab/DigitalControl.dir/NXT/Lesson10.dir/paper58.pdf)) |
| LQR, ADRC, observer kiểu Pybricks | [`observer.c`](https://github.com/pybricks/pybricks-micropython/blob/master/lib/pbio/src/observer.c) dựa trên mô hình điện của từng loại động cơ LEGO; động cơ TT ở đây chưa nhận dạng. Lỗi còn lại nằm giữa bánh và sàn, vòng điều khiển không thấy |
| [Gyrodometry](https://www.cs.cmu.edu/~motionplanning/papers/sbp_papers/integrated2/borenstien_gyro.pdf) (chỉ dùng gyro khi lệch encoder) | Sinh ra để tránh gyro trôi nhiều trong hành trình dài. Lệnh ở đây dài vài giây, gyro giữ hướng khớp camera trong nhiễu |
| UMBmark | Hiệu chỉnh đường kính hai bánh và khoảng cách bánh cho hướng tính từ encoder. Ta lấy hướng từ gyro; chỉ có ích cho chế độ dự phòng khi gyro hỏng |
| Bù điện áp pin (kiểu [`battery.c`](https://github.com/pybricks/pybricks-micropython/blob/master/lib/pbio/src/battery.c)) | Vòng vị trí đã tự gánh: cùng lệnh ở 7,4 và 7,9 V cho encoder 46,0 và 46,1 cm, camera 49,0 đến 49,4 [đo]; mô phỏng 6,6 đến 8,4 V gần như không đổi. Chỉ xét lại nếu đo lúc pin yếu thấy khác |
| Thêm feedforward kS, kV, kA ([WPILib](https://docs.wpilib.org/en/latest/docs/software/advanced-controls/introduction/introduction-to-feedforward.html)) | Đã có phần tương đương kS (`run`, `dead`) và kV (đường cong `curve_a`). Gia tốc đặt nhỏ nên kA không đáng kể |
| Đường tốc độ hạn giật (S-curve) | Chưa có bằng chứng nào cho thấy giật gia tốc là nguyên nhân. [Hình thang](https://docs.wpilib.org/en/2025/docs/software/advanced-controls/controllers/trapezoidal-profiles.html) đang dùng là đủ; hạ `accel` rẻ hơn |
| Quỹ đạo góc tham chiếu khép vòng khi quay | Góc cuối đã lệch đích không quá 1,0 độ theo gyro (18 lượt) |
| Lưu `turn_ratio`, `lead`, `pulse` khi tắt máy | Học lại sau vài lệnh; `lead` đo được 0,055 đến 0,099 quanh mặc định 0,06. Chỉ `gyro_scale` là đáng lưu |

Pybricks cũng làm hai việc ta đang làm: lấy hướng từ gyro thay cho hiệu hai bánh ([`drivebase.c`](https://github.com/pybricks/pybricks-micropython/blob/master/lib/pbio/src/drivebase.c)) và bám độ trôi khi đứng yên. Phần ta chưa có là hệ số tỉ lệ riêng từng máy, lưu trong bộ nhớ: `heading_correction`, `angular_velocity_scale` ([tài liệu](https://docs.pybricks.com/en/latest/hubs/primehub.html), [`imu.c`](https://github.com/pybricks/pybricks-micropython/blob/master/lib/pbio/src/imu.c)).

## Danh sách đo ngắn nhất

Dùng `tools/robot_bench.py` (lệnh `reset`, `read`, `fwd`, `back`, `set`). A, B, E đủ để quyết định; C chỉ khi B còn sai; D tuỳ chọn.

| | Việc | Cần tay Thắng | Đọc kết quả |
|---|---|---|---|
| A | `reset`, đẩy robot thẳng 100 cm dọc thước bằng tay, `read`. Một lượt tiến, một lượt lùi | Có: đẩy robot | Hai chiều ra 100 ±1 cm: encoder đúng, sai số là do động (trượt). Ra khoảng 101,6: là 1.170 xung mỗi vòng. Hai chiều khác nhau: encoder đếm lệch theo chiều |
| B | `fwd 30`, `back 30` ở tốc độ 10 và 50, mỗi ô 3 lượt, bằng code `main`. Dán vạch dưới trục bánh, đo bằng thước | Có: đặt robot, đọc thước | Đây là số đầu tiên cho code hiện tại. Trong ±1 cm thì dừng ở đây |
| C | Lặp B ở tốc độ 50 sau `set accel 600`, `set decel 600`, rồi 300 | Có | Sai giảm theo gia tốc: trượt, đổi mặc định. Không giảm: xét bù (3b) |
| D | Quay chậm bằng điện thoại (240 khung/giây) một bánh có chấm băng dính, lúc dừng và lúc bắt đầu lùi | Có | Thấy bánh đứng mà thân còn đi (hay bánh quay mà thân chưa đi) |
| E | Chương trình rảnh: `reset`, quay robot bằng tay đúng 10 vòng cùng chiều, khoảng 1 vòng mỗi 3 giây, dừng khớp vạch, `read`. `gyro_scale = 3600 / số đọc được`. Kiểm bằng `turn right 360` 5 lần | Có: quay robot | Số đọc nên quanh 3570. Làm thêm chiều ngược để kiểm |

Những phép đo đã ghi ở `docs/completeness.md` (pin yếu 6,8 V, tốc độ tối đa để chốt `RPM_AT_SPEED_100`, 100 cm, chặn bánh) vẫn cần; lần đo pin yếu cũng là lúc kiểm lại kết luận về bù điện áp.

## Điều chưa chắc

- Mọi số quãng và góc thật đều từ một camera, một robot, một tấm thảm; chưa có thước.
- Nguyên nhân sai quãng chưa được xác định; giả thuyết trượt mới chỉ khớp dấu và xu hướng.
- Không biết code hiện tại còn sai bao nhiêu ở `fwd 30` tốc độ 50.
- Hệ số gyro 1,0084 dựa vào 5 lượt 360 độ; 3 lượt 180 độ mới nhất không khớp.
- Tỉ số xe quay, số xung mỗi vòng và tốc độ tối đa vẫn như `docs/gearbox.md`.
