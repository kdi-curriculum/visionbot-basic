# Chương trình dò line cho sa bàn oval

Nghiên cứu và số mô phỏng: [docs/research/line-follow.md](../../docs/research/line-follow.md). Mỗi file là một chương trình Python cho app OhStem (dán vào tab Python, bấm Run). Chỉ dùng API công khai của `vbot` cùng `robot._line5()`.

| File | Họ | Khi nào dùng |
|---|---|---|
| `lf_map.py` | D+ nhớ đường | **Chạy thử trước** với giá cảm biến hiện tại (mắt 15 cm trước trục). Trục bánh bám theo các điểm vạch mắt đã thấy; vào cua thì dừng, quay tại chỗ tìm vạch kế tiếp. Lượt về đi lại theo đường đã nhớ. |
| `lf_pd.py` | A PD | Khi giá cảm biến mới đưa mắt về 5 đến 10 cm trước trục (sửa `EYE`). Ở 15 cm trục cắt vào trong cua 4 đến 6 cm. |
| `lf_scan.py` | B quét rồi đi | Bản `lf_scan7` của phiên 21/12 (thêm: lượt cuối cũng đi thêm `EYE` cm); `BIAS = 0` là cách quét của `lf_scan5`. Chỉ để so sánh. |
| `lf2_app.py` | A (lf2) | Mã app sinh ra từ chương trình khối lf2, giữ nguyên để so mô phỏng với lần chạy thật. |

Trước khi chạy `lf_map.py`: đo lại khoảng cách từ trục bánh tới hàng mắt và sửa `EYE` (mô phỏng: sai 2 cm thì tỉ lệ xong vòng giảm từ 69% xuống 29 đến 79%). Đặt robot với trục bánh trên vạch ở đầu tự do của đoạn dưới phải (hay ở chữ T), mũi theo vạch.

Log in ra terminal của app:

- `Q x y side s -> góc`: một lần quét (toạ độ trục theo encoder, cm; phía cua 1 trái, −1 phải, 0 chưa biết; góc tìm được, `none` là không thấy).
- `LF cuối đường, lượt n, quãng cm, quét n`: hết một lượt.
- `LF dừng: ...`: dừng vì giới hạn an toàn (vùng tối rộng quá `WIDE` cm, quá `MAX_CM` cm, quá `MAX_SCANS` lần quét, không thấy vạch).
- `LF kết thúc: ...`: hết chương trình.

Chạy trên mô phỏng (không cần robot):

```
nice -n 10 python3 tools/sim_line.py examples/line_follow/lf_map.py            # 1 vòng, cả hai đầu xuất phát
nice -n 10 python3 tools/sim_line.py examples/line_follow/lf_map.py --seeds 16 --noise
nice -n 10 python3 tools/sim_line.py examples/line_follow/lf_pd.py --eye 5 --set EYE=5
```
