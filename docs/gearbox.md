# Động cơ, hộp số, encoder bánh xe Vision Bot

Viết 21/12/2026 để chốt `TICKS_PER_REV` và `RPM_AT_SPEED_100` trong `vbot.py`. Mỗi số ghi rõ một trong ba loại:

- **[nguồn]**: lấy từ datasheet, trang bán hàng hay thư viện chính thức (link ở cuối).
- **[suy luận]**: tính từ số nguồn hay số đo, chưa ai đo trực tiếp.
- **[đo]**: đã đo trên robot `ohstem-yolo-uno-ec34` (ngày, cách đo).

24/12 đã đổi `TICKS_PER_REV` từ 1152 thành 1092 theo số đo ở mục 2. `RPM_AT_SPEED_100` chưa đổi, đề xuất ở mục 6. Các số đo có ngày trước 24/12 trong file này được tính với 1.152 xung/vòng và giữ nguyên: muốn đổi ra độ bánh hay cm thật thì nhân 1,055 (1152 / 1092).

## 1. Động cơ là loại nào

Động cơ bánh có dạng TT (hộp số nhựa 1:48, trục ra hai phía) gắn sẵn bo encoder Hall hai kênh, giống SparkFun DG01D-E. **Chưa có datasheet của chính động cơ OhStem**, nên mọi số nguồn dưới đây là của SparkFun và chỉ dùng để ước lượng.

| Thông số | Giá trị | Loại |
|---|---|---|
| Điện áp | 4,5 đến 9 V | [nguồn] datasheet DG01D-E |
| Tỉ số truyền | 1:48 (danh nghĩa, xem mục 2) | [nguồn] datasheet |
| Không tải | 140 RPM ở 4,5 V, 0,15 A | [nguồn] datasheet |
| Không tải | 240 RPM ở 6 V, 100 mA | [nguồn] trang sản phẩm, SparkFun tự đo |
| Mô-men kẹt | 0,15 N·m (datasheet); 1 kg·cm ≈ 0,098 N·m ở 6 V (SparkFun tự đo) | [nguồn] |
| Dòng kẹt | 0,75 A ở 6 V (datasheet); 700 mA (SparkFun tự đo) | [nguồn] |
| Encoder | datasheet ghi "6 for 1 round", hai kênh H1, H2 vuông pha; trang sản phẩm ghi 585 xung mỗi vòng | [nguồn] |
| Ảnh dao động kí trong datasheet | chu kì mỗi kênh 1,112 ms (899 Hz) và 1,129 ms (888 Hz), không ghi điện áp động cơ | [nguồn] |
| TT 1:48 không encoder (loại phổ biến) | khoảng 120 RPM ở 3 V, 250 RPM ở 6 V | [nguồn] BC Robotics |

Hai số 140 RPM và 240 RPM của SparkFun lấy từ hai lần đo khác nhau (datasheet nhà máy và SparkFun tự đo), không phải một đường đặc tính.

## 2. Số xung encoder mỗi vòng bánh

### Cách `vbot.py` đang tính

`TICKS_PER_REV = 1092` (từ 24/12; trước đó 1152 = 6 × 48 × 4). Một xung là 0,330 độ bánh, 0,187 mm quãng đường với bánh 65 mm.

### Đo 24/12: 1.092 xung mỗi vòng

Robot kê bánh, đánh dấu vạch trên bánh, quay bằng khối "quay bánh … vòng" ở tốc độ 30 với `TICKS_PER_REV = 1152`, đọc số xung in ra và đo góc vạch dư (bánh trái, chiều tới):

| Lệnh | Xung đếm được | Vạch dư so với số vòng lệnh | Xung mỗi vòng | Loại |
|---|---|---|---|---|
| 5 vòng | 5778 | khoảng 103° | 1.093 | [đo] |
| 10 vòng | 11542 | khoảng 205 đến 208° | 1.091 đến 1.092 | [đo] |

Kiểm lại với một số gần đó, `TICKS_PER_REV = 1089`:

- 10 vòng: bánh trái thiếu khoảng 7°, bánh phải thiếu khoảng 8° (đo góc từ ảnh, sai số cỡ 5°) [đo]. Hai bánh dùng chung một số.
- Đi thẳng tới 80 cm trên sàn gạch: bánh dừng gần đúng đường ron kế tiếp (nhìn qua ảnh) [đo].

Chốt **1.092** (số đo cho khoảng 1.090 đến 1.095). Số này ứng với tỉ số truyền 45,5: 6 × 45,5 × 4 (driver MDV2 đếm cả cạnh lên, cạnh xuống của hai kênh, kiểu X4). **Tỉ số 45,5 và 6 xung mỗi kênh là suy luận từ số đo, chưa ai đếm răng hộp số** [suy luận]. Mọi lượt đo ở tốc độ 30, trên một robot; robot khác chưa đo.

Vì số cũ lớn hơn số đo 5,5%, trước 24/12 bánh quay dư khoảng 5,5% so với số vòng hay số cm đã lệnh, và `distance()` báo thiếu chừng ấy [suy luận]. Sau khi đổi, cùng một số tốc độ (ví dụ 50) bánh chạy chậm hơn trước khoảng 5%, đúng với thang 100 = 200 RPM.

### 585 xung từ đâu

Có hai cách giải thích, cách thứ hai khớp đúng số:

1. 6 × 48 × 2 = 576 (đếm hai cạnh của một kênh, hay cạnh lên của hai kênh). Cách này lệch 585 khoảng 1,5% [suy luận].
2. **12 × 48,75 = 585.** Thư viện XRP của SparkFun (`XRPLib/encoder.py`) tính tỉ số truyền từ số răng 30/14 × 28/16 × 36/9 × 26/8 = 48,75 và lấy 12 xung X4 mỗi vòng trục động cơ. Tài liệu WPILib về robot XRP cũng ghi 12 CPR và 585 xung mỗi vòng bánh [nguồn]. Trang sản phẩm SparkFun (cặp động cơ đỏ) có giới thiệu dòng XRP, nên 585 nhiều khả năng là số của động cơ XRP: 3 xung mỗi kênh mỗi vòng (đĩa nam châm 6 cực, tức "6 for 1 round" là 6 cực), tỉ số thật 48,75 [suy luận].

Vậy tỉ số "1:48" của hộp số TT là danh nghĩa (robot của mình ra khoảng 45,5, xem trên). Ít nhất một mẫu TT có số răng cho 48,75. Một người dùng trên diễn đàn SparkFun tự tháo DG01D-E và báo 1:45 với 3 nam châm; đây là nguồn chưa kiểm, chỉ ghi lại [nguồn, độ tin thấp].

### Số đo trước 24/12 (tính với 1.152)

Nếu động cơ OhStem giống XRP (12 xung X4 mỗi vòng động cơ), driver sẽ chỉ đếm 585 xung mỗi vòng bánh. Khi đó `vbot.py` (chia 1152) báo quãng đường bằng một nửa quãng thật. Số đo cho thấy không phải vậy:

| Lần đo | Quãng encoder (chia 1152, bánh 65 mm) | Quãng thật | Tỉ số thật/encoder | Loại |
|---|---|---|---|---|
| 29/11, webcam, đi thẳng 20 cm cả tiến lẫn lùi | | | 1,01 trung bình | [đo] |
| 29/11, line từ chỗ giao tới cuối vạch | 12,4 cm | 11,9 cm (ảnh) | 0,96 | [đo] |
| 21/12, tốc độ 1 trong 5 giây | 3,6 cm | 3,5 cm (camera) | 0,97 | [đo] |
| 21/12, tốc độ 2 trong 5 giây | 7,2 cm | 6,8 cm (camera) | 0,94 | [đo] |
| 21/12, lùi 20 cm tốc độ 30 | 19,8 cm | 20,4 cm (camera) | 1,03 | [đo] |
| 21/12, tiến 20 cm tốc độ 30 | 19,8 cm | 22,1 cm (camera) | 1,12 | [đo] |
| 21/12, tốc độ 10 trong 3 giây | 21,0 cm | 23,6 cm (camera) | 1,12 | [đo] |
| 21/12, tốc độ 50 trong 1,5 giây (hướng 45 độ) | 47,0 cm | 51,0 cm (camera) | 1,09 | [đo] |

Kết luận lúc 21/12: driver đếm cỡ 1.100 đến 1.200 xung mỗi vòng bánh (576 hay 585 bị loại vì lệch gấp đôi) [suy luận từ số đo]. Camera sai cỡ ±3% (mục 5) và chênh giữa tiến với lùi nên chưa tách được các số gần nhau; phép đo 24/12 ở trên tách được.

Theo 1.092 thì quãng encoder trong bảng dài thêm 5,5%, tỉ số thật/encoder nhân 0,948 (ví dụ lùi 1,03 thành 0,98, tiến 1,12 thành 1,06).

## 3. RPM không tải theo điện áp

Hai cách nối hai số SparkFun:

- **Nội suy thẳng** 140 RPM ở 4,5 V và 240 RPM ở 6 V: 66,7 RPM mỗi volt, cắt trục 0 ở 2,4 V.
- **Tỉ lệ thuận** từ điểm 6 V: 40 RPM mỗi volt. Động cơ DC có tốc không tải gần tỉ lệ với điện áp, chỉ trừ một phần nhỏ cho sụt áp chổi than và ma sát. Hai số của BC Robotics (120 RPM ở 3 V, 250 RPM ở 6 V) cho 43 RPM mỗi volt, cắt trục ở 0,2 V, gần cách này hơn.

Cắt trục ở 2,4 V là quá cao cho một động cơ nhỏ, nên nội suy thẳng nhiều khả năng ước cao khi trên 6 V. Bảng dưới là điện áp **đặt lên động cơ** (sau sụt áp driver), toàn bộ là [suy luận]:

| Điện áp động cơ | Nội suy thẳng (RPM) | Tỉ lệ thuận (RPM) |
|---|---|---|
| 5,0 V | 173 | 200 |
| 6,0 V | 240 | 240 |
| 6,5 V | 273 | 260 |
| 7,0 V | 307 | 280 |
| 7,4 V | 333 | 296 |
| 8,0 V | 373 | 320 |
| 8,4 V | 400 | 336 |

Pin robot là 2S: khoảng 8,4 V khi đầy, 7,4 V danh định, 6,8 V khi bộ đo coi là pin yếu. Driver đọc được 7,5 đến 7,6 V tối 21/12.

### Sụt áp ở driver

Driver MDV2 (I2C 0x54) điều khiển M1, M2 qua vi điều khiển riêng; chưa biết chip cầu H. Cầu MOSFET (loại TB6612, DRV8833) sụt khoảng 0,2 đến 0,7 V ở 0,3 đến 0,7 A; cầu transistor lưỡng cực (loại L298, L9110) sụt 1,5 đến 2,5 V [suy luận, số điển hình của các loại chip, chưa đo]. **Cần đo:** đồng hồ vạn năng hai cực M+, M- của một bánh lúc chạy 100%, so với số pin driver báo.

### Khi có tải

Trên sàn phẳng, lúc chạy đều, mô-men cần rất nhỏ so với mô-men kẹt. Lúc tăng tốc 1.200 độ/giây² (`accel` trong `vbot.py`, 0,68 m/s² ở mép bánh), robot nặng 0,8 kg (giả định, chưa cân) cần khoảng 0,27 N mỗi bánh, tức 9 mN·m, bằng 6 đến 9% mô-men kẹt, nên tốc độ tụt khoảng chừng ấy [suy luận]. Cộng ma sát hộp số, lốp: ước tốc độ có tải bằng 0,85 đến 0,9 tốc không tải ở cùng điện áp [suy luận].

### Số đo trên robot

| Ngày | Điều kiện | Kết quả | Loại |
|---|---|---|---|
| 29/11 | đặt thẳng % duty, không vòng điều khiển | 25% không nhúc; 30% chỉ một chiều nhúc; 35% lên 115 RPM sau 0,5 giây và còn tăng; 40% lên 138 RPM. Bánh trái nhanh hơn phải khoảng 10% | [đo] |
| 21/12, pin 7,5 V | tốc độ 10 (20 RPM, 120 độ/giây) | 118,3 và 118,2 độ/giây, lệch -1,4% | [đo] |
| 21/12, pin 7,5 V | tốc độ 50 (100 RPM, 600 độ/giây), 1,5 giây | 594 và 608 độ/giây, lệch -1,0% và +1,4% | [đo] |
| 21/12, pin 7,5 V | tốc độ 100 (200 RPM, 1.200 độ/giây), 1 giây, hai lượt | 759 đến 792 độ/giây, lệch -34 đến -37% | [đo] |

Độ/giây của các lượt 21/12 tính với 1.152 xung/vòng; độ bánh thật lớn hơn 5,5%, cột phần trăm lệch không đổi.

**Số tốc độ 100 trên không cho biết động cơ có đạt 200 RPM hay không.** Tham chiếu tăng tốc 1.200 độ/giây², nên mất đúng 1 giây mới lên 1.200 độ/giây. `robot_bench.py` tính tốc độ trung bình từ 300 ms tới hết lệnh. Nếu bánh bám đúng tham chiếu, trung bình đó đã chỉ khoảng (360 + 1.200) / 2 = 780 độ/giây, khớp 759 đến 792 [suy luận]. Muốn đo tốc tối đa, phần chạy đều phải dài hơn phần tăng tốc (mục 6).

Số 29/11 gợi ý động cơ mạnh hơn số SparkFun: 40% duty của khoảng 7,5 V là 3 V trung bình mà đã 138 RPM và còn tăng, tức từ 46 RPM mỗi volt trở lên. Ở 100% duty, tốc không tải có thể từ 300 RPM trở lên [suy luận, độ tin thấp: điều khiển PWM không tuyến tính hẳn với duty, và số đó là lúc còn đang tăng tốc].

## 4. Đổi ra cm/giây

Bánh 65 mm [đo, thước]: 1 RPM = 0,340 cm/giây; 1 RPM = 6 độ bánh/giây = 18,2 xung/giây (1.092 xung/vòng).

| RPM | cm/giây | độ bánh/giây | xung/giây | Ghi chú |
|---|---|---|---|---|
| 2 | 0,68 | 12 | 36 | tốc độ 1 khi 100 = 200 RPM |
| 20 | 6,8 | 120 | 364 | tốc độ 10 |
| 100 | 34,0 | 600 | 1.820 | tốc độ 50 |
| 140 | 47,6 | 840 | 2.548 | |
| 180 | 61,3 | 1.080 | 3.276 | đề xuất tạm (mục 6) |
| 200 | 68,1 | 1.200 | 3.640 | `RPM_AT_SPEED_100` hiện tại |
| 240 | 81,7 | 1.440 | 4.368 | |

Ở 200 RPM bánh, trục động cơ quay 9.100 RPM (tỉ số 45,5), mỗi kênh Hall 910 Hz (6 xung mỗi vòng) [suy luận]. Datasheet cho thấy kênh Hall chạy sạch ở 899 Hz. Nếu 6 xung mỗi kênh thì 899 Hz ứng với 198 RPM bánh, nằm giữa 140 (4,5 V) và 240 (6 V); nếu 3 xung (giống XRP) thì 395 RPM, cần khoảng 10 V. Datasheet không ghi điện áp lúc chụp, nên ảnh này không phân định được [suy luận].

## 5. Quãng camera dài hơn encoder khi tiến

Số trong mục này tính với 1.152 xung/vòng. Với 1.092 thì chênh khi tiến còn khoảng 3 đến 6% (thay vì 9 đến 12%), còn khác biệt giữa tiến và lùi vẫn như cũ.

Tối 21/12, tốc độ 10 trong 3 giây: encoder 21,0 cm (bánh 373 và 369 độ), camera 23,6 cm. Tiến 20 cm tốc độ 30 cũng lệch như vậy (19,8 so với 22,1). Đã kiểm từng chỗ có thể sai trong cách camera tính (`tools/camera.py`, chạy lại trên ảnh gốc của lượt đó):

| Giả thuyết | Kiểm thế nào | Kết quả | Loại |
|---|---|---|---|
| Độ cao marker sai | tính lại với 8,5 / 9,5 / 10,5 cm | 24,0 / 23,6 / 23,4 cm: mỗi cm sai độ cao chỉ đổi quãng khoảng 1%. Sai độ cao co giãn đều mọi khoảng cách quanh chân webcam (webcam cao 92,9 cm); muốn sai 12% thì độ cao phải sai khoảng 9 cm | [đo trên ảnh] |
| f ống kính sai | hiệu chỉnh f 1.425 so với f 1.580 (k1 -0,40 và -0,45) | 23,6 so với 23,9 cm | [đo trên ảnh] |
| Hướng, khoảng lệch marker tới trục bánh (5,1 cm trước, 0,7 cm trái) | hướng đổi 1,1 độ giữa hai ảnh | dời trục do khoảng lệch dưới 0,1 cm. Hướng tính trong khung robot lúc trước khi chạy, nên ±2 độ hướng chỉ đổi quãng tiến 0,06% | [suy luận] |
| Thang đo camera khác nhau theo vị trí | cạnh marker đo trên ảnh so với 4,8 cm | gần webcam (x khoảng 19) -2,5%, xa (x khoảng 43) +0,5 đến +0,8%. Thang lệch khoảng 3% trên đoạn 24 cm, làm quãng sai khoảng 1%, không tới 12% | [đo trên ảnh] |
| Robot còn trôi sau khi encoder đọc | `robot_bench.py` chờ 300 ms sau khi dừng rồi mới đọc encoder; camera chụp sau đó 0,5 đến 0,8 giây | ở 6,8 cm/giây phải trôi thêm gần 0,4 giây mới đủ 2,6 cm, mà encoder vẫn đếm phần trôi | [suy luận] |
| Tiến và lùi trên cùng đoạn sàn | lùi 20 từ x 42,7 về 22,3, rồi tiến 20 từ 22,4 lên 44,5, cùng hướng gần 0 | camera 20,4 và 22,1 cm, encoder 19,8 cả hai | [đo] |

Phép thử cuối loại được phép tính của camera. Phép đổi ảnh ra toạ độ sàn chỉ phụ thuộc vị trí marker trên ảnh. Hai lượt tiến và lùi đi qua cùng một đoạn sàn, cùng hướng, nên mọi sai số thang đo (độ cao, f, k1, góc ô) phải giống nhau ở cả hai. Thế mà lượt tiến dài hơn lượt lùi 1,7 cm với cùng số encoder. README phiên 29/11 (repo vision-bot, `demo/chay-that/README.md`) cũng đã ghi: lần tiến nào cũng xa hơn lần lùi, mỗi cặp tiến rồi lùi xe dời 1 đến 2 cm về phía mũi. Số 1,01 của 29/11 là trung bình cả tiến lẫn lùi nên không lộ ra.

**Không tìm thấy lỗi trong cách tính của camera.** Chênh lệch nằm ở robot: khi tiến, robot đi xa hơn số vòng bánh. Nguyên nhân chưa rõ. Có thể bánh đa hướng phía trước, lốp, hay encoder đếm thiếu theo một chiều. Riêng khe hở bánh răng thì không giải thích được, vì lượt tốc độ 10 đi sau một lượt tiến, không đổi chiều. Cần một phép đo độc lập với cả hai cách: lượt tiến tới (tốc độ 10 hay `fwd 20 30`) có dán vạch băng dính dưới trục bánh trước và sau, đo bằng thước. Thước khớp camera thì encoder (hay bánh) có vấn đề khi tiến; thước khớp encoder thì camera có vấn đề mà bảng trên chưa thấy.

**Sai số của camera** (từ ảnh 21/12) [đo trên ảnh]:

- Cạnh marker đo được lệch 4,8 cm từ -3,4% (sát webcam) tới +0,8% (phía xa). `tools/camera.py` cảnh báo khi lệch trung bình quá 3%, và ghi cột `camera_marker_err_pct` vào CSV.
- Hướng: nén lại ảnh JPEG làm hướng ở phía xa ô đổi 1,4 độ. Ở đó marker chỉ rộng khoảng 43 điểm ảnh. Mức Q18 cho quay 90 và 180 độ là ±2 độ, nên với phần `turn` nên coi số camera là số tham khảo và vẫn đo lại bằng thước đo góc khi kết quả sát mức.
- Vị trí: hai ảnh liên tiếp lúc robot đứng yên lệch dưới 0,05 cm. Quãng 20 cm sai cỡ ±1 cm (khoảng 3 đến 4%), theo độ lệch cạnh marker giữa hai đầu đoạn.

## 6. Đề xuất cho `RPM_AT_SPEED_100`

`vbot.py` đặt 200 RPM, tạm. Yêu cầu (Q15, `docs/decisions.md`): pin yếu (6,8 V) vẫn đạt tốc độ 100, và vòng điều khiển vị trí còn dư duty để bù.

Ước lúc pin 6,8 V [suy luận]:

| Driver sụt | Điện áp động cơ | Không tải (tỉ lệ thuận) | Có tải (× 0,85 đến 0,9) | Chừa 15% duty để bù |
|---|---|---|---|---|
| 0,3 đến 0,7 V (cầu MOSFET) | 6,1 đến 6,5 V | 244 đến 260 RPM | 207 đến 234 RPM | 176 đến 199 RPM |
| 2 V (cầu lưỡng cực) | 4,8 V | 192 RPM | 163 đến 173 RPM | 139 đến 147 RPM |

Theo số SparkFun, 200 RPM lúc pin yếu là sát mức hoặc quá mức. Theo số 29/11, động cơ của mình có thể mạnh hơn. Vì vậy:

- **Chưa đổi 200 khi chưa có số đo.** Nếu phải chốt trước khi đo thì dùng 180 RPM (61 cm/giây). Đó là mức giữ được ở 6,8 V nếu driver là cầu MOSFET và động cơ bằng SparkFun.
- **Đo tốc tối đa** (pin đầy, rồi pin 6,8 V), xem trace duty (`tools/run_tests.py` lưu trace, nhánh `fix/smooth-low-speed`):
  1. Trên sàn: `set accel 4000` (tăng tốc trong 0,3 giây), rồi `time forward 0.9 100`. Robot đi khoảng 50 cm, và tốc độ `robot_bench.py` tính (từ 300 ms tới hết) là tốc chạy đều. Xong gửi `set accel 1200`.
  2. Nhấc bánh khỏi sàn: `time forward 3 100`, lấy tốc chạy đều trong trace làm tốc không tải.
  3. Đo điện áp M+, M- lúc chạy 100% để biết sụt áp driver.
- **Cách chốt:** gọi `v` là tốc chạy đều trên sàn lúc pin 6,8 V khi duty đã kịch 100% (hay tốc cao nhất đạt được). Đặt `RPM_AT_SPEED_100` = 0,85 × `v`, làm tròn xuống bội số 10. Nếu `v` từ 235 RPM trở lên thì giữ 200.
- Phép đo tốc độ 100 trong 1 giây của bộ đo hiện nay không dùng được để chốt số này (mục 3). Nên đổi thành một trong hai cách trên khi gộp nhánh trace.

`docs/decisions.md` (Q15) ghi "động cơ danh định 300 RPM". Không nguồn nào ở trên cho số đó: SparkFun ghi 140 RPM ở 4,5 V và 240 RPM ở 6 V. Nếu 300 RPM lấy từ tài liệu OhStem thì cần thêm link vào đây.

## Nguồn

- SparkFun, DG01D-E datasheet: <https://cdn.sparkfun.com/assets/4/b/4/5/4/DG01D-E-sparkfun_Datasheet.pdf> (điện áp, tỉ số, tốc không tải 4,5 V, mô-men và dòng kẹt, "6 for 1 round", ảnh dao động kí).
- SparkFun, Hobby Motor with Encoder - Plastic Gear (Pair, Red), ROB-24053: <https://www.sparkfun.com/hobby-motor-with-encoder-plastic-gear-pair-red.html> (số SparkFun tự đo ở 6 V, 585 xung mỗi vòng).
- Open-STEM, `XRPLib/encoder.py`: <https://github.com/Open-STEM/XRP_MicroPython/blob/main/XRPLib/encoder.py> (số răng 30/14 × 28/16 × 36/9 × 26/8 = 48,75; 12 xung mỗi vòng trục động cơ).
- WPILib, Getting to know the XRP: <https://docs.wpilib.org/en/latest/docs/xrp-robot/getting-to-know-xrp.html> (12 CPR, 585 xung mỗi vòng bánh).
- BC Robotics, 6VDC "TT" Hobby Gearmotor: <https://bc-robotics.com/shop/3-6vdc-hobby-gearmotor/> (TT 1:48 khoảng 120 RPM ở 3 V, 250 RPM ở 6 V).
- SparkFun Community, "DG01D-E ppr" (23/01/2026): <https://community.sparkfun.com/t/dg01d-e-ppr/67867> (người dùng tháo máy, báo 1:45 và 3 nam châm; chưa kiểm).
- Số đo trên robot: repo vision-bot, `demo/chay-that/README.md` mục "Số đo" và "Webcam ANYKA trên server"; `rnd/notes/pid-quay-2026-10-14.md`; lượt đo tối 21/12 (`results/q17_20261221_193524_full.csv`, ảnh camera, log bench).
