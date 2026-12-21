# Bộ nhận diện Blueprint — VISION BOT (M2.1 · KDI)

Bộ poster và logo phong cách **bản vẽ kỹ thuật (blueprint)** cho extension Blockly **VISION BOT** (`visionbot-basic`) của KDI trên `app.ohstem.vn`, vẽ theo đúng cấu hình phần cứng robot Vision Bot học phần M2.1 (mẫu 1 với cụm tay kẹp mới).

## Ý tưởng thiết kế

- **Phong cách bản vẽ kỹ thuật (CAD Blueprint):** Nền xanh blueprint chuyển sắc sâu (`#12459c` → `#0d3b8c` → `#082966`), hệ lưới tọa độ mảnh hai cấp (10 px / 40 px), khung bản vẽ chia vùng (`A–C`, `1–4`) và khung tên kỹ thuật (title block) góc dưới phải.
- **Đúng cấu trúc robot thật M2.1 (hình chiếu isometric 3/4):**
  - **Khung xe kim loại đục lỗ đều** vát mũi trước, có 2 khe + logo cắt phía đuôi, gắn **2 bánh lớn ở đuôi (`Ø65`, khoảng cách bánh `116,6` mm)** với mâm 8 lỗ bầu dục.
  - **Hộp mạch điều khiển đen trên nóc** đặt trên trụ đỡ, thể hiện rõ dãy LED trạng thái ở mép trước và nút nguồn/cổng phía sau.
  - **Cột thẳng đứng đục lỗ** ở đầu xe, trên đỉnh gắn **hộp camera vuông nghiêng xuống 40°** (có màn hình + 2 nút phía sau và nón quét FOV phía trước).
  - **Tay kẹp mới (`GRIPPER M4`)** gắn giữa cột: hai hàm cong mở ra phía trước, bánh răng trụ ăn khớp ở gốc hàm và hộp động cơ phía sau — kèm hình trích **`DETAIL A · GRIPPER M4`** nhìn từ trên xuống ở góc trên phải.
  - **Cảm biến siêu âm (`SONAR`)** vát góc gắn trên cột ngay phía trên tay kẹp, và thanh **cảm biến dò line 5 mắt (`LINE ×5`)** dưới mũi xe.
- **Khả năng đọc ở kích thước nhỏ:**
  - Chữ **`VISION BOT`** cỡ lớn đậm trong title block cùng nhãn **`M2.1 · KDI`**, vẫn đọc rõ khi poster thu nhỏ về `240×160`.
  - **`logo.svg`** giản lược nét dày, giữ trọn dáng nhìn nghiêng 3/4 đặc trưng (cột camera, tay kẹp cong có bánh răng, bánh đuôi lớn), nhận diện rõ ở `48×48`.
- **Thuần vector, không phụ thuộc ngoài:** Không nhúng ảnh raster, không dùng font ngoài (chỉ dùng `sans-serif` và `monospace` hệ thống).

## Bảng mã màu

| Vai trò | Mã màu | Ghi chú |
|---|---|---|
| Nền blueprint sáng → đậm | `#12459c` → `#0d3b8c` → `#082966` | Gradient nền bản vẽ kỹ thuật |
| Mảng khối sáng / cạnh bên / đuôi | `#1650ad` / `#0e3c8a` / `#0b3173` | Phân tách mặt khối 3D đơn sắc blueprint |
| Khối tối (hộp mạch, lốp, title block) | `#061d4a` / `#072459` / `#08265e` | Tăng tương phản cho hộp điều khiển & chữ tiêu đề |
| Nét vẽ chính & chữ tiêu đề | `#ffffff` | Đường bao kỹ thuật, chữ `VISION BOT` |
| Nét phụ & nhãn phụ | `#bae6fd` / `#e0f2fe` | Đường gióng chú thích, `M2.1 · KDI`, `DETAIL A` |
| Nhấn kỹ thuật & kích thước | `#7dd3fc` / `#38bdf8` | Đường kích thước `Ø65`, `116,6`, tia FOV camera, LED |

## Danh sách file

- `poster.svg` — Poster blueprint vector thuần (`viewBox="0 0 480 320"`).
- `poster.png` — Bản xuất PNG `480×320` px từ `poster.svg`.
- `logo.svg` — Logo vuông phong cách blueprint (`viewBox="0 0 256 256"`).
- `logo-128.png` — Bản xuất PNG `128×128` px từ `logo.svg`.
- `README.md` — Tài liệu mô tả thiết kế, mã màu và lệnh xuất PNG.

## Lệnh render lại PNG từ SVG

Sử dụng `cairosvg` thông qua `uvx`:

```bash
uvx --with cairosvg python -c "
import cairosvg
cairosvg.svg2png(url='brand/poster.svg', write_to='poster.png', output_width=480, output_height=320)
cairosvg.svg2png(url='brand/logo.svg', write_to='brand/logo-128.png', output_width=128, output_height=128)
"
```
