# Dò line giữ trục bánh trên vạch (sa bàn oval, 22/12/2026)

Thắng giao 21/12: robot dò line mà **trục bánh luôn trên vạch** và chạy được "1 vòng": từ đầu đoạn dưới phải theo vạch tới chữ T, quay đầu 180°, chạy về chỗ xuất phát, thử cả hai chiều. Nhật kí các bản đã thử trên robot thật: `results/handoff/linefollow/NHAT-KY-CHAY.md` (không có trong git).

## Kết luận

1. **Với giá cảm biến hiện tại (mắt 15 cm trước trục), chạy thử `examples/line_follow/lf_map.py` trước.** Trên mô phỏng nó giữ trục cách vạch trung vị 0,7 đến 0,8 cm, lệch lớn nhất trung vị 3,5 cm khi bám đường; 41/47 lượt có nhiễu giữ lệch dưới 4,9 cm, tức vạch còn nằm giữa tâm hai bánh (cách trục 5,8 cm). Không nhiễu: xong "1 vòng" cả hai chiều. Có nhiễu: xong 69% số lượt. Đổi lại nó chậm, khoảng 80 giây một vòng (lf2 khoảng 10 giây cho nửa vòng), vì mỗi cua phải dừng quét 4 đến 6 lần.
2. **Nên đưa mắt về khoảng 5 cm trước trục** khi làm lại giá. Ở 5 cm, PD đơn giản (`lf_pd.py`, `EYE = 5`, `K = 4`) giữ trục cách vạch trung vị 0,2 cm, lớn nhất 0,8 cm, khoảng 35 giây một vòng, không cần quét. 8 đến 10 cm vẫn tốt (trung vị 0,7 đến 1,1 cm, lớn nhất 2,5 đến 3 cm). 3 cm thì PD dao động, không xong vòng nào.
3. Chưa thuật toán nào xong vòng chắc chắn khi có nhiễu (cao nhất 69% với mắt 15 cm, 56% với mắt 10 cm). Lỗi còn lại chủ yếu là **xử lí hai đầu đường**: tưởng hết đường giữa chừng, dừng cách điểm cuối hơn 6 cm, quay đầu ở chữ T rồi bắt lại vạch lệch. Phần bám vạch đã ổn. Đây là chỗ cần thử trên robot thật.
4. Hai họ "quét rồi đi" (`lf_scan5`, `lf_scan7`) không xong vòng nào trên mô phỏng, hỏng ở ra cua trái, giống lần chạy thật của `lf_scan5`.

## Mô phỏng

`tools/sim_line.py` chạy **đúng file chương trình gửi lên robot** trên `vbot.py` thật, dùng đồng hồ ảo và mô hình bánh xe của `tests/sim_motion.py` (bộ điều khiển vị trí bánh, ramp tăng tốc, phanh, `turn_angle` theo cảm biến góc đều là mã thư viện thật). Thêm vào:

| Phần | Mô hình | Nguồn số |
|---|---|---|
| Sa bàn | Toạ độ theo đoạn thẳng (sàn xoay 12,4°): hai đoạn thẳng y = 16,7 và 46,7; hai nửa vòng tròn R 15 cm tâm x = 43,6 và −3,1; đầu tự do x = 29,5; chữ T x = 14,9 (thanh ngang ±5,8 cm); 2 vạch ngang x = 32,25 và 7,84 (±5,8 cm); khe hở 15 cm thẳng hàng; vạch rộng 1,8 cm | Chiếu điểm tối của `anh3.jpg` xuống sàn bằng `demo/chay-that/localize.py` rồi khớp đường thẳng, đường tròn (sai số khớp 0,5 cm) |
| Viền | Băng keo xanh ở mép phải từ x = 64 (cách đỉnh cua phải 4,5 cm), băng keo đen mép trên từ y = 56,75, ngoài thảm (x < −25,5, y < 6,3, y > 58,9) đều đọc là đen | Cùng ảnh, 4 góc thảm chiếu xuống sàn |
| Cảm biến | 5 mắt cách nhau 0,87 cm, S1 bên trái; mỗi mắt là đốm bán kính 0,35 cm, số thô 3900 (trắng) đến 1600 (đen) theo phần đốm nằm trên vạch, ngưỡng 3000 như `vbot_sensors.Line5`; hàng mắt cách trục `EYE` cm | `demo/chay-that/README.md` 29/11, `vbot_sensors.py` |
| Vòng lặp chương trình | `asleep_ms(3)` mất khoảng 20 ms (51 lần đọc mỗi giây) | Nhật kí 21/12 |
| Quay tại chỗ | Trượt: 1 độ robot cần 3,0 độ bánh (set_wheels 25 ≈ 100°/s, đo thật 93°/s); tâm quay nằm 3,4 cm trước trục | Nhật kí 21/12, `demo/chay-that/README.md` |
| Đi cung | Trượt một nửa giữa "chỉ khi hai bánh ngược chiều" và "mọi chênh lệch tốc độ" | Chọn để lf2 trên mô phỏng gần lần chạy thật nhất (xem dưới) |
| Nhiễu (`--noise`) | Xuất phát lệch tới 3 cm mọi hướng và ±10°; mỗi mắt đọc sai 0,3% số lần; bánh trượt (hệ số bánh 0,97 đến 1, mỗi giây 0,5 lần một bánh mất 40% trong 0,15 s); trượt quay 2,7 đến 3,3; tâm quay 2 đến 4,5 cm; trượt khi đi cung 0,3 đến 0,7; vòng lặp 17 đến 23 ms | |

Chỉ số (mỗi lượt chạy):

- **Xong "1 vòng"**: trục tới cách chữ T (hay đầu tự do, nếu xuất phát ở T) dưới 4 cm, rồi chương trình tự dừng với trục cách chỗ xuất phát không quá 6 cm, trục không bao giờ lệch quá 10 cm, không ra khỏi thảm.
- **Lệch trục**: khoảng cách từ trung điểm trục bánh tới tâm vạch, lấy mỗi 50 ms. Bảng "bám đường" chỉ lấy các mẫu cách hai đầu đường hơn 12 cm (bỏ đoạn quay đầu), gần với cách đo `axle_err.py` trên video.
- **Bắt nhầm**: trục rời vạch chính quá 3 cm và chạy lên một vạch khác (vạch ngang, chân T, băng keo, sàn) trong 1,5 cm.
- **Tưởng hết đường**: chương trình in "cuối đường" mà trong 4 giây sau đó trục không tới gần đầu đường nào.

Hai chiều: `ccw` xuất phát ở đầu tự do, đi ngược kim đồng hồ tới T rồi về; `cw` xuất phát ở chữ T, đi thuận kim tới đầu tự do rồi về.

### Mô phỏng so với robot thật

Chạy mã app thật của lf2 (`examples/line_follow/lf2_app.py`, có `asleep_ms(50)` mỗi vòng như app sinh ra):

| | Robot thật (video 22:39, `axle_err.py`) | Mô phỏng, không nhiễu |
|---|---|---|
| Đường đi | Hết vòng tới chữ T trong khoảng 11 s | Qua cua phải, đoạn trên, dừng ở đầu cua trái (mất vạch quá 20 vòng lặp) |
| Lệch trục | Trung vị 3,0 cm; lớn nhất 7,4 đến 8 cm (ở cua) | Trung vị 1,7 cm; lớn nhất 5,5 cm (ở cua phải) |
| Hình dạng | Trục cắt vào trong cua | Trục cắt vào trong cua phải, cùng chỗ |

`lf_scan` (bản lf_scan7, và `BIAS = 0` là lf_scan5) trên mô phỏng qua cua phải, đoạn trên, cua trái rồi hỏng ở ra cua trái, giống lần chạy thật của lf_scan5.

Mô phỏng khắt khe hơn robot thật với lf2 (lf2 rất nhạy với độ trượt khi đi cung: trượt 0,3 hay 0,7 thì dừng ngay ở cua phải). Vì vậy coi các số dưới đây là **so sánh tương đối giữa các thuật toán**, không phải số tuyệt đối sẽ đo được trên robot.

## Vì sao khó

Mắt cách trục L = 15 cm, cua bán kính R = 15 cm. Trục nằm trên vạch, hướng theo tiếp tuyến thì mắt ở cách tâm cua √(R² + L²) = 21,2 cm, tức ra ngoài vạch 6,2 cm, ngoài tầm hàng mắt (rộng 3,5 cm). Muốn mắt thấy vạch thì robot phải xoay vào trong 30° (dây cung 15 cm trên cung R 15 cm), mà xe vi sai chỉ đi theo hướng mũi, nên trục cũng đi theo dây cung và cắt vào trong. Bám mắt (PD) liên tục thì trục cắt vào; muốn trục đúng vạch thì phải **dừng lại nhìn** (quay tại chỗ không làm trục rời chỗ, trừ 3,4 cm do tâm quay lệch) rồi đi theo đường đã thấy.

Độ lệch ngoài của mắt khi trục trên vạch: 3 cm: 0,3 cm; 5 cm: 0,8 cm; 8 cm: 2,0 cm; 10 cm: 3,0 cm; 15 cm: 6,2 cm. Đến khoảng 5 cm thì vạch vẫn trong hàng mắt, bám mắt liên tục là đủ.

## Các thuật toán

| Họ | File | Cách làm |
|---|---|---|
| A PD | `lf_pd.py` | Như lf2: lệch = (S4 + 2·S5) − (S2 + 2·S1), bánh SP ± K·lệch (+ D). Vạch rộng thì đi thẳng. Mất vạch thì dừng, quay tại chỗ tìm lại (về phía vạch trôi ra 55°, phía kia 20°). Hết vạch sau vạch rộng gặp trên đoạn thẳng là chữ T; tìm không thấy là đầu tự do. Trục đi thêm cho tới điểm cuối, quay 180°. |
| B quét rồi đi | `lf_scan.py` | lf_scan7 của phiên 21/12 (BIAS 1: trong cua quét 60° phía cua, 20° phía ngoài) và lf_scan5 (BIAS 0: quét ±50°). Mỗi lần quét xong đi thẳng 6 cm. |
| D nhớ đường | `lf_map.py` | Tính toạ độ robot từ `robot.distance()` và `robot.angle()` 51 lần mỗi giây. Mỗi lần mắt thấy vạch rõ (vạch ở giữa hàng mắt, hai lần đọc liền nhau cùng chỗ, nối tiếp được cuối đường đã nhớ), ghi điểm vạch. Trục bám điểm cách nó 6 cm trên đường đã nhớ (pure pursuit). Đường nhớ phía trước còn dưới 3 cm, hay vạch vừa trôi ra mép hàng mắt rồi mất 4 cm: dừng, quay tại chỗ từ hướng đang đi về phía cua tới 55° (phía kia 20°), lấy **lần cắt vạch đầu tiên** (vạch trôi qua cả hàng mắt, trước sau đều trắng, không lúc nào 4 mắt tối), nối vào đường nhớ bằng cung tròn tiếp tuyến, quay về hướng đường, đi tiếp. Không thấy: lùi 5 cm quét lại; vẫn không thấy là cuối đường. |
| D+ | `lf_map.py` (`REUSE = 1`, mặc định) | Như D, nhưng lượt về đi lại theo đường đã nhớ ở lượt đi, không quét; mắt chỉ dùng để kéo vị trí robot về đường nhớ (5% mỗi lần thấy vạch). |

Một bản "quét rồi đi theo cung" không nhớ đường (họ C, quét, quay về, đi cung tới điểm vạch) đã viết thử và bỏ: nó cũng phải nhớ điểm vạch theo encoder để đi cung, tức là một phiên bản kém của D.

Những gì làm thuật toán D tốt lên trên mô phỏng (mỗi bước đo bằng 32 lượt có nhiễu):

| Thay đổi | Lí do |
|---|---|
| Lấy lần cắt vạch **đầu tiên** khi quét từ hướng đang đi về phía cua | Phía trong cua trống; vạch ngang, mép băng keo nằm xa hơn. Chọn "gần góc dự đoán nhất" hay lọc theo độ cong làm bỏ sót vạch thật khi ước lượng sai. |
| Lần cắt phải trôi qua cả hàng mắt (vị trí vạch đổi ít nhất 1,7 cm) | Đầu mút vạch ngang, góc băng keo chỉ chạm vài mắt. |
| Không ghi điểm khi vạch chạm S1 hay S5 | Mép băng keo xanh bên phải cua phải: ghi vào thì đường nhớ trôi ra mép (tỉ lệ xong từ 59% xuống 3%). |
| Hai lần đọc liền nhau cùng chỗ mới ghi | Một lần đọc sai không thành điểm vạch (9% lên 28%). |
| Khi quét không thấy, lùi 5 cm quét lại | Vạch kế tiếp trùng chỗ giao với vạch ngang, hay một lần đọc sai làm hỏng lần cắt. |
| Điểm nội suy của cung nối bị thay bằng số đo của lần quét sau | Cung nối chỉ là đoán. |
| Lượt về theo đường đã nhớ (D+) | Bớt một nửa số lần quét, là nửa số cơ hội hỏng (54% lên 69%), nhanh hơn 30 giây. |
| Tốc độ 15 thay 20, điểm bám 6 cm thay 5 cm | 62% lên 78% trên 32 lượt. |

## Bảng so sánh (mắt 15 cm, mỗi dòng 2 lượt không nhiễu + 48 lượt có nhiễu)

`nice -n 10 python3 tools/line_follow_bench.py algos --seeds 24`

| Thuật toán | Không nhiễu: xong / 2; lệch trung vị, lớn nhất; thời gian | Có nhiễu: xong | lệch trung vị | lệch lớn nhất (trung vị các lượt; tệ nhất) | thời gian (trung vị) | bắt nhầm / lượt | lượt có tưởng hết đường |
|---|---|---|---|---|---|---|---|
| A PD, K 8 như lf2 | 0/2; 3,2, 7,6 cm; – | 6/48 (12%) | 3,1 cm | 7,1; 12,8 cm | 59 s | 1,2 | 8 |
| A PD, K 4 | 2/2; 3,5, 6,1 cm; 45 s | 16/48 (33%) | 3,4 cm | 6,1; 11,8 cm | 47 s | 0,6 | 4 |
| B quét đều ±50° (lf_scan5) | 0/2; 2,6, 12,2 cm; – | 0/48 | 2,7 cm | 12,2; 15,6 cm | – | 0,9 | 30 |
| B quét lệch về phía cua (lf_scan7) | 0/2; 3,0, 14,9 cm; – | 0/48 | 3,0 cm | 11,8; 15,1 cm | – | 1,5 | 31 |
| D nhớ đường, lượt về quét lại | 2/2; 0,9, 5,1 cm; 126 s | 26/48 (54%) | 0,9 cm | 4,3; 10,6 cm | 112 s | 0,8 | 12 |
| **D+ nhớ đường, lượt về theo đường nhớ** | **2/2; 0,7, 4,2 cm; 85 s** | **33/48 (69%)** | **0,9 cm** | **4,2; 10,6 cm** | **78 s** | **0,6** | **8** |

Chỉ phần bám đường (bỏ 12 cm ở mỗi đầu):

| Thuật toán | Không nhiễu: lệch trung vị; lớn nhất | Có nhiễu: lệch trung vị | lệch lớn nhất (trung vị; tệ nhất) | thời gian trục lệch > 3 cm |
|---|---|---|---|---|
| A PD, K 8 | 3,6; 7,0 cm | 3,6 cm | 6,9; 12,8 cm | 57% |
| A PD, K 4 | 3,8; 5,8 cm | 4,0 cm | 5,9; 8,2 cm | 64% |
| B lf_scan5 | 2,6; 12,1 cm | 2,7 cm | 12,0; 15,3 cm | 42% |
| B lf_scan7 | 2,5; 12,7 cm | 2,8 cm | 10,1; 15,0 cm | 46% |
| D | 0,8; 4,3 cm | 0,8 cm | 3,7; 10,6 cm | 2% |
| **D+** | **0,7; 3,7 cm** | **0,8 cm** | **3,5; 10,6 cm** | **2%** |

PD với K 4 giữ trục đều hơn K 8 (lf2) nhưng vẫn cắt vào trong cua khoảng 4 cm suốt cua: đó là giới hạn hình học, chỉnh hệ số không bỏ được.

### Từng loại nhiễu (D+ và PD K 4, mỗi dòng 24 lượt)

`nice -n 10 python3 tools/line_follow_bench.py noise --seeds 12`

| Nhiễu | PD K 4: xong; lệch bám đường trung vị; lớn nhất (trung vị; tệ nhất) | D+: xong; lệch trung vị; lớn nhất (trung vị; tệ nhất) |
|---|---|---|
| Xuất phát lệch ±3 cm, ±10° | 42%; 3,8; 5,6; 6,5 cm | 83%; 0,7; 3,6; 7,3 cm |
| Mắt đọc sai, vòng lặp 17 đến 23 ms | 38%; 3,8; 5,9; 8,6 cm | 79%; 0,7; 3,7; 9,2 cm |
| Bánh trượt | 46%; 3,8; 5,6; 6,6 cm | 67%; 0,8; 3,5; 4,0 cm |
| Trượt quay, tâm quay, trượt đi cung | 42%; 3,9; 5,7; 6,5 cm | 83%; 0,7; 3,5; 4,5 cm |

### Đặt sai khoảng cách mắt trong chương trình (`EYE` = 15, mắt thật 13 hay 17 cm)

| | PD K 4: xong; lệch trung vị | D+: xong; lệch trung vị |
|---|---|---|
| Mắt thật 13 cm | 50%; 2,6 cm | 79%; 0,9 cm |
| Mắt thật 17 cm | 17%; 4,9 cm | 29%; 0,9 cm |

Đo kĩ khoảng cách trục tới hàng mắt trước khi chạy `lf_map.py` (bản cũ của giá đo được 16,7 đến 17 cm, nhật kí 21/12 ghi khoảng 15 cm).

## Quét khoảng cách mắt–trục

`nice -n 10 python3 tools/line_follow_bench.py eye --seeds 16` (mỗi dòng 2 lượt không nhiễu + 32 lượt có nhiễu; hệ số chỉnh theo từng khoảng cách: PD `K` 4 ở 3, 5, 15 cm, 8 ở 8 cm, 6 ở 10 cm; D+ `LOOK`, `MARGIN` nhỏ lại theo khoảng cách)

| Mắt–trục | PD: lệch bám đường trung vị; lớn nhất (không nhiễu) | PD có nhiễu: lệch trung vị; lớn nhất (trung vị; tệ nhất); xong | D+ có nhiễu: lệch trung vị; lớn nhất (trung vị); xong |
|---|---|---|---|
| 3 cm | 2,7; 6,0 cm (dao động) | 1,8; 5,4; 7,5 cm; 0% | 2,7; 6,0 cm; 0% |
| **5 cm** | **0,2; 0,8 cm** | **0,2; 0,8; 6,3 cm; 53%** | 2,0; 5,5 cm; 0% |
| 8 cm | 0,6; 2,4 cm | 0,7; 3,1; 8,3 cm; 31% | 2,2; 7,6 cm; 3% |
| 10 cm | 0,8; 2,0 cm | 1,1; 2,5; 8,6 cm; 56% | 0,9; 4,4 cm; 56% |
| 15 cm | 3,8; 5,8 cm | 4,0; 5,9; 8,2 cm; 38% | **0,8; 3,5 cm; 72%** |

- **Khoảng cách tốt nhất: khoảng 5 cm** (4 đến 6 cm). Trục gần như nằm đúng vạch chỉ với PD, nhanh (35 giây một vòng), không cần quét. Dưới 4 cm thì hàng mắt quá gần trục, PD mất ổn định (lái theo mắt chậm pha so với hướng xe).
- 8 đến 10 cm vẫn dùng được với PD (trục cách vạch dưới 1 cm, lớn nhất 2,5 đến 3 cm), cho thêm chỗ đặt giá.
- D+ chỉ có lợi khi mắt xa (15 cm). Ở 5 đến 8 cm mắt luôn thấy vạch nên D+ không dừng quét, mà bám theo điểm nhớ với điểm bám ngắn thì kém PD; chưa chỉnh D+ cho khoảng cách này.
- Tỉ lệ xong vòng ở mọi khoảng cách đều còn dưới 60% do xử lí hai đầu đường (tưởng hết đường, chữ T), không do bám vạch. Phần này cần chỉnh trên robot thật.
- **Nếu buộc giữ 15 cm**: D+ (`lf_map.py`) giữ trục cách vạch trung vị 0,8 cm, lớn nhất trung vị 3,5 cm (41/47 lượt có nhiễu giữ lệch dưới 4,9 cm suốt phần bám đường, tức vạch còn nằm giữa tâm hai bánh), nhưng mỗi vòng khoảng 80 giây và xong vòng khoảng 70% trên mô phỏng có nhiễu. PD ở 15 cm thì trục cắt vào trong cua 4 đến 6 cm, khoảng 65% thời gian lệch quá 3 cm.

## Chương trình chạy thật

| Thứ tự | File | Đặt trước khi chạy | Mô phỏng kì vọng (mắt 15 cm) |
|---|---|---|---|
| 1 | `examples/line_follow/lf_map.py` (dán bản `tools/app_code.py`) | `EYE` 16,1. Trục bánh trên vạch ở đầu tự do, mũi theo vạch | Không nhiễu: xong 1 vòng cả hai chiều; lệch bám đường trung vị 0,7 cm, lớn nhất 3,7 cm; 75 đến 85 s; 15 đến 16 lần quét ở lượt đi (kể cả 2 lần ở cuối đường), lượt về không quét. Có nhiễu: xong 69% |
| 2 | `examples/line_follow/lf_pd.py` | Như trên | Không nhiễu: xong 1 vòng; lệch trung vị 3,8 cm, lớn nhất 5,8 cm (cắt trong cua); 45 s. Có nhiễu: xong 33% |

Giới hạn an toàn có trong cả hai: dừng khi vùng tối rộng (4 mắt trở lên) dài quá `WIDE` cm (ra khỏi thảm, băng keo), quá `MAX_CM` cm quãng đường, quá `MAX_SCANS` (hay `MAX_FINDS`) lần quét, quét không thấy vạch lúc xuất phát hay sau khi quay đầu. Log ngắn: `examples/line_follow/README.md`.

Khi chạy thật nên ghi lại: log terminal (các dòng `Q`, `LF`) và video để đo lệch trục bằng `axle_err.py`. Nếu robot dừng ở cua với "cuối đường": tăng `NEAR` (60 đến 70) hay `BACK`. Nếu bắt nhầm vạch ngang: giảm `NEAR`. Nếu trục lệch ra ngoài sau mỗi lần quay tại chỗ: đo lại tâm quay (`PIVOT`).

## Chạy thật 22/12 và sửa (bản `lf_map.py` sau PR #9 head 7e6a25d)

Claude chạy `lf_map.py` 3 lượt chiều 1 (xuất phát đầu tự do), thư viện `main` 0f056a6, robot chạy MicroPython 1.22.2. Video, trace camera, log: `results/video/1222_0951*_lfmap_*`, `1222_1014*`, `1222_1016*` (không có trong git). Cả 3 lượt hỏng ở cua phải đầu tiên.

| Hiện tượng | Nguyên nhân | Sửa |
|---|---|---|
| Robot đứng yên khoảng 25 giây sau khi bấm Run | Không phải logic dò line. Thời gian từ lúc bấm Run tới lúc robot nhúc nhích tỉ lệ với cỡ file: `lf_map.py` (20 KB) cả 3 lượt đều 25,7 đến 25,9 s; các chương trình nhỏ (`loop_setwheels15`, `stoptest`, `pos_start`, khoảng 1 KB) 3,0 đến 3,5 s. App gửi mã qua BLE khoảng 1 KB/s. Log in `SETUP ms 1218` và `SEED` xong ngay, tức chương trình chỉ bắt đầu chạy ở cuối khoảng chờ. | `tools/app_code.py` bỏ chú thích và thụt lề còn 1 dấu cách: `lf_map.py` 23,6 KB còn 12,5 KB (chờ ước khoảng 13 s). Chạy trên mô phỏng cho cùng kết quả với bản đầy đủ. |
| Sau lần quét đầu, robot không đi theo cung mà đi gần như thẳng, rồi ra ngoài cua | Lỗi tính hướng sau khi quét. Lúc quét xong robot đang xoay 30 đến 45° về phía cua; quay tại chỗ quanh điểm 3,4 cm phía trước làm trục dời 1 đến 2,5 cm sang phải. Chương trình tính góc quay về điểm bám từ chỗ trục **đang lệch** đó, nên sau khi quay về (trục về lại chỗ cũ) mũi xe lệch trái thêm khoảng 10° so với điểm bám. Camera: sau quét, hướng xe +21 đến +24° so với trước quét (cần khoảng +11°). Pure pursuit sau đó phải bẻ phải, xe lỡ cua. Mô phỏng cũng có lỗi này (cùng +24°), nhưng xe mô phỏng dừng quét lại sau 6 cm và cứu được. | `face(x, y)`: tính hướng cần quay từ chỗ trục sẽ đứng **sau khi quay** (lặp 4 lần theo tâm quay `PIVOT`); điểm bám chọn từ chỗ trục trước khi quét. Dùng cho mọi lần quay tại chỗ về một điểm. |
| Dừng lượt 3 ở x = 66,6 | Vùng an toàn của `app_run.py` (x ≤ 66). Đỉnh cua phải: trục trên vạch ở x khoảng 64 đến 65 (toạ độ sàn), nên chỉ còn 1 đến 2 cm. | Đề xuất nới vùng an toàn bên phải lên khoảng 70 (băng keo xanh bắt đầu ở x khoảng 68,5) khi chạy `lf_map.py`. |

Sửa thêm trong lần này:

- `EYE = 16,1` (CAD của giá cảm biến, Thắng chốt) trong `lf_map.py` và `lf_pd.py`. Ở 16,1 cm, khi trục trên vạch thì mắt lệch ra ngoài cua khoảng 7 cm, tức chạy đúng trên băng keo xanh ở cua phải.
- Lượt về theo đường nhớ không còn dừng vì "vùng tối rộng" (mắt chạy trên băng keo ngoài cua). Thay bằng an toàn mới: trục cách đường nhớ quá `OFF_MAP` = 8 cm thì dừng.
- Ở chữ T, điểm cuối lấy theo chỗ mắt thấy vạch rộng cuối cùng (đường nhớ dừng trước T vài cm vì mắt không ghi điểm trên thanh ngang).
- Log có giờ (`T<ms từ lúc follow>`) ở mỗi lần đổi trạng thái: `FOLLOW`, `SEED`, `STOP` (lí do dừng quét: `rem` đường nhớ còn lại, `early` vạch trôi ra mép), `SCAN n at x y h side`, `SCAN n end -> góc, điểm`, `BACK`, `ARC k along map turn`, `BEHIND`, `END`, `END at T`, `TURN180`, `REUSE`, `DONE`; và `LOOP <ms>`: thời gian trung bình một vòng lặp bám đường, in sau mỗi 100 vòng liền không dừng.

Mô phỏng với `EYE` 16,1 (mắt thật 16,1 cm), bản sau sửa:

| Vòng lặp chương trình | Không nhiễu | Có nhiễu (32 lượt): xong; lệch bám đường trung vị; lớn nhất (trung vị) | Thời gian |
|---|---|---|---|
| 20 ms (giả định cũ) | 2/2 xong; 0,9; 4,3 cm | 66%; 0,9; 4,9 cm | 81 s |
| 60 ms (nếu robot chậm hơn) | 2/2 xong; 0,9; 4,5 cm | 56%; 0,9; 4,4 cm | 87 s |

`lf_pd.py` với `EYE` 16,1 (bản so sánh): chiều ngược kim xong, lệch trung vị 4,2 cm (cắt trong cua như dự đoán); chiều thuận kim quay đầu xong không bắt lại vạch.

Chưa biết thời gian một vòng lặp thật của `lf_map.py`: dòng `LOOP` trong lần chạy sau sẽ cho biết. Nếu trên khoảng 40 ms thì chạy lại mô phỏng với `--loop-ms` đó.

## Đề xuất khối dò line trong thư viện

Nên có, vì học sinh không tự viết được nhớ đường và quét. Chưa sửa `vbot.py`; đề xuất API:

```python
robot.line_position()          # vị trí vạch dưới hàng mắt (cm, phải dương), None khi không thấy, 'wide' khi 4 mắt trở lên
await robot.follow_line(speed, until='end')   # dò line tới khi: 'end' (hết đường), 'cross' (vạch ngang kế tiếp),
                                              # hay một số cm; trả 'end', 'cross', 'cm', 'lost'
await robot.follow_line(speed, until='end', axle=True)   # giữ trục trên vạch (cách của lf_map), chậm hơn
robot.p['line_eye_cm'] = 15    # khoảng cách hàng mắt–trục, đo một lần, lưu vào vbot_config.json
```

Khối tương ứng: "dò line tốc độ … tới [hết đường / vạch ngang / … cm]", "vị trí vạch". Với giá mắt 5 cm, `follow_line` chỉ cần PD với phát hiện vạch ngang và cuối đường; phần quét chỉ cần khi mắt xa trục.

## Giới hạn

- Mô hình trượt khi đi cung chưa đo trên robot; chọn để lf2 gần với lần chạy thật, nhưng lf2 trên mô phỏng vẫn không tới được chữ T. Số tuyệt đối có thể khác robot thật vài cm và vài chục phần trăm tỉ lệ xong.
- Không mô hình độ trễ đọc của mạch line, ánh sáng, vạch sờn, logo in giữa sa bàn.
- Hình học sa bàn lấy từ một ảnh webcam, sai khoảng 1 đến 2 cm.

## Công cụ

```
nice -n 10 python3 tools/sim_line.py <chương trình> [--set TÊN=giá trị] [--eye cm] [--eye-err cm]
        [--start ccw|cw|both] [--seeds n --noise [start,read,slip,body]] [--trace t.json] [--log]
nice -n 10 python3 tools/line_follow_bench.py algos|noise|eye|eyeerr --seeds n [--out kq.json]
uv run --with matplotlib python3 tools/plot_line_sim.py hinh.png t_ccw.json t_cw.json
```

Hình (mô phỏng không nhiễu; chấm là trục bánh tô màu theo độ lệch, đường cam là mắt giữa):

![lf_map hai chiều](img/lf_map.png)

![PD, quét rồi đi, lf2](img/baselines.png)
