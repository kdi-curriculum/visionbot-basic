# Chương trình dò line cho sa bàn oval

Nghiên cứu và số mô phỏng: [docs/research/line-follow.md](../../docs/research/line-follow.md). Mỗi file là một chương trình Python cho app OhStem (dán vào tab Python, bấm Run). Chỉ dùng API công khai của `vbot` cùng `robot._line5()`.

| File | Họ | Khi nào dùng |
|---|---|---|
| `lf_map.py` | D+ nhớ đường | **Chạy thử trước** với giá cảm biến hiện tại (mắt 15 cm trước trục). Trục bánh bám theo các điểm vạch mắt đã thấy; vào cua thì dừng, quay tại chỗ tìm vạch kế tiếp. Lượt về đi lại theo đường đã nhớ. |
| `lf_pd.py` | A PD | Khi giá cảm biến mới đưa mắt về 5 đến 10 cm trước trục (sửa `EYE`). Ở 15 cm trục cắt vào trong cua 4 đến 6 cm. |
| `lf_scan.py` | B quét rồi đi | Bản `lf_scan7` của phiên 21/12 (thêm: lượt cuối cũng đi thêm `EYE` cm); `BIAS = 0` là cách quét của `lf_scan5`. Chỉ để so sánh. |
| `lf2_app.py` | A (lf2) | Mã app sinh ra từ chương trình khối lf2, giữ nguyên để so mô phỏng với lần chạy thật. |

`EYE = 16.1` theo CAD giá cảm biến (Thắng chốt 22/12); đổi giá thì sửa (mô phỏng: sai 2 cm thì tỉ lệ xong vòng giảm rõ). Đặt robot với trục bánh trên vạch ở đầu tự do của đoạn dưới phải (hay ở chữ T), mũi theo vạch.

App gửi mã qua BLE khoảng 1 KB/s: `lf_map.py` đầy đủ (24 KB) chờ khoảng 25 giây sau Run mới chạy. Dán bản rút gọn (bỏ chú thích, thụt lề 1 dấu cách, 12,5 KB):

```
python3 tools/app_code.py examples/line_follow/lf_map.py > /dev/shm/lf_map_app.py
```

Log in ra terminal của app (`T<ms>` là mili giây từ lúc bắt đầu dò line; toạ độ trục theo encoder, cm, x theo hướng lúc xuất phát, y sang trái):

- `T.. SEED ok n`: xong bước đầu (thấy vạch trước mặt, n điểm nhớ).
- `T.. LOOP ms, at x y, map n`: thời gian trung bình một vòng lặp bám đường (100 vòng liền).
- `T.. STOP rem r early e side s map n`: dừng để quét (r cm đường nhớ còn lại phía trước; e = 1 khi vạch vừa trôi ra mép rồi mất; phía cua 1 trái, −1 phải).
- `T.. SCAN n at x y h side` / `T.. SCAN n end -> góc, x y`: bắt đầu, kết thúc lần quét (góc so với hướng trước quét; `none` là không thấy).
- `T.. ARC k along map turn`: nối điểm quét vào đường nhớ (độ cong k, 1/cm), quay `turn` độ về điểm bám.
- `T.. BACK`, `BEHIND turn`, `END n`, `END at T +cm`, `TURN180`, `REUSE map n`, `DONE`.
- `LF cuối đường, lượt n, quãng cm, quét n`: hết một lượt.
- `LF dừng: ...`: dừng vì giới hạn an toàn (vùng tối rộng quá `WIDE` cm ở lượt đi, trục rời đường nhớ quá `OFF_MAP` cm ở lượt về, quá `MAX_CM` cm, quá `MAX_SCANS` lần quét, không thấy vạch).
- `LF kết thúc: ...`: hết chương trình.

Chạy trên mô phỏng (không cần robot):

```
nice -n 10 python3 tools/sim_line.py examples/line_follow/lf_map.py   # mắt 16,1 cm, 1 vòng, cả hai đầu xuất phát
nice -n 10 python3 tools/sim_line.py examples/line_follow/lf_map.py --loop-ms 60 --log   # vòng lặp chậm
nice -n 10 python3 tools/sim_line.py examples/line_follow/lf_map.py --seeds 16 --noise
nice -n 10 python3 tools/sim_line.py examples/line_follow/lf_pd.py --eye 5 --set EYE=5
```
