# Bộ nhận diện Logo — VISION BOT (M2.1 · KDI)

Bộ logo và poster cho extension Blockly **VISION BOT** (`visionbot-basic`) trên `app.ohstem.vn`, dành cho học sinh THCS (11–15 tuổi).

## Ý tưởng thiết kế

- **Góc nhìn kỹ thuật từ trên xuống (top-down rover):** Hình khối phẳng, tối giản, cân đối trục dọc giúp dễ nhận diện ở cả kích thước nhỏ (48×48, 128×128) và không bị trẻ con.
- **Đặc trưng phần cứng Vision Bot M2.1:**
  - **Càng kẹp phía trước** mở lên trên, ôm gọn **2 vòng sóng siêu âm** đang quét phía trước.
  - **Thanh cảm biến line 5 mắt** nằm ngay mũi xe (mắt giữa sáng xanh ngọc biểu thị trạng thái bắt line).
  - **Cụm mắt siêu âm / quang học kép** đặt trong khoang tối trung tâm, thể hiện chủ đề "Vision".
  - **2 bánh xe encoder** đối xứng hai bên với rãnh chia vạch rõ nét, kết hợp **3 khe tản nhiệt kỹ thuật** ở đuôi khung xe.
- **Poster (`480×320`):** Kết hợp biểu tượng robot với khung ngắm quang học (viewfinder) ở 4 góc, tên **VISION BOT** đậm rõ và nhãn **M2.1 · KDI** phía dưới.

## Bảng mã màu

| Vai trò | Mã màu | Ghi chú |
|---|---|---|
| Xanh mòng két chủ đạo | `#0f7b6c` | Trùng màu nhóm khối Blockly VISION BOT |
| Gradient nền sáng / đậm | `#149684` → `#085248` (`#084e45` ở poster) | Tạo chiều sâu nhẹ quanh `#0f7b6c` |
| Khoang cảm biến (nền tối) | `#07443c` (`#063a33` → `#0a5248`) | Tăng tương phản cho cụm mắt & line 5 mắt |
| Nét & thân xe | `#ffffff` | Thân robot, bánh xe, càng kẹp, chữ chính |
| Nhấn cảm biến (mint) | `#5eead4` | Sóng siêu âm, tâm cảm biến, mắt line giữa |
| Chữ phụ | `#ccfbf1` | Nhãn `M2.1 · KDI` trên poster |

## Danh sách file

- `logo.svg` — Logo vuông vector thuần (`viewBox="0 0 256 256"`), không ảnh raster, không font ngoài.
- `logo-128.png` — Bản xuất PNG `128×128` px từ `logo.svg`.
- `poster.svg` — File nguồn vector (`viewBox="0 0 480 320"`, dùng font hệ thống `sans-serif`) cho poster extension.
- `../poster.png` (gốc repo, `config.json` trỏ tới) — Poster `480×320` px hiển thị trong danh sách extension OhStem.

## Cách tạo lại PNG từ SVG

Chạy lệnh sau bằng `cairosvg` qua `uvx` (không cần cài đặt toàn cục):

```bash
uvx --with cairosvg python -c "
import cairosvg
cairosvg.svg2png(url='brand/logo.svg', write_to='brand/logo-128.png', output_width=128, output_height=128)
cairosvg.svg2png(url='brand/poster.svg', write_to='poster.png', output_width=480, output_height=320)
"
```
