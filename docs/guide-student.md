# Thẻ khối VISION BOT cho học sinh

Các khối nằm trong nhóm **VISION BOT** (màu xanh mòng két) trên app OhStem. Giáo viên xem thêm [`guide-teacher.md`](guide-teacher.md).

## Bắt đầu

Mọi chương trình mở đầu bằng:

> khi Yolo UNO khởi động → **khởi tạo Vision Bot bánh trái E1 bánh phải E2**

Lúc đèn trên robot sáng vàng, để robot đứng yên, đừng chạm vào. Đèn chớp xanh lá là xong (khoảng 1 giây).

## Di chuyển

| Khối | Robot làm gì |
|---|---|
| di chuyển [tới/lùi] (30) cm tốc độ (50) | Đi thẳng đúng 30 cm rồi dừng |
| quay [trái/phải] (90) độ tốc độ (50) | Quay tại chỗ đúng 90 độ rồi dừng |
| di chuyển [hướng] tốc độ (50) trong (2) giây | Chạy 2 giây rồi dừng |
| di chuyển [hướng] tốc độ (50) | Chạy mãi, tới khi gặp lệnh di chuyển khác hay "dừng" |
| bánh trái (50) bánh phải (50) | Đặt riêng từng bánh, từ -100 đến 100. Số âm là bánh quay lùi. Hai số khác nhau thì robot rẽ cong |
| dừng | Robot dừng ngay |
| quãng đường đã đi (cm) | Số cm robot đã đi. Đi lùi thì số giảm |
| góc quay của robot (độ) | Số độ robot đã quay. Quay phải là số dương, quay trái là số âm |
| đặt lại quãng đường và góc về 0 | Đưa hai số trên về 0 |

- Tốc độ từ 0 đến 100. Tốc độ 50 là khoảng 34 cm mỗi giây.
- Khối có số cm, số độ, số giây thì robot làm xong mới chạy khối tiếp theo.
- Khối "chạy mãi" thì chương trình đi tiếp ngay, robot vẫn chạy.

## Càng kẹp

| Khối | Robot làm gì |
|---|---|
| [mở/đóng] càng | Robot dừng lại, rồi mở hay đóng càng. Càng tự dừng khi kẹp vào vật |

Khi càng đang chạy, đừng chạm vào robot.

## Cảm biến line 5 mắt

Năm mắt nhìn xuống sàn, S1 bên trái, S5 bên phải.

| Khối | Trả về |
|---|---|
| cảm biến line phát hiện S1 [●/○] … S5 [●/○] | **đúng** khi 5 mắt thấy giống hình đã chọn (● thấy vạch đen, ○ thấy nền) |
| cảm biến line đọc giá trị [S3] | **1** khi mắt đó thấy vạch đen, **0** khi thấy nền |

## Cảm biến khoảng cách

| Khối | Trả về |
|---|---|
| đọc cảm biến khoảng cách (cm) | khoảng cách tới vật phía trước, tính bằng cm. **999** là không đo được |
| cảm biến khoảng cách [<] (30) cm | **đúng** khi vật gần hơn 30 cm |

## Cảm biến màu

| Khối | Trả về |
|---|---|
| cảm biến màu | màu robot đang thấy. Lưu vào biến để robot "học" màu |
| đang thấy màu (biến) | **đúng** khi màu đang thấy giống màu đã lưu trong biến |
| đang thấy màu [đỏ/xanh lá/xanh dương] | **đúng** khi robot thấy màu đó, không cần học trước |

Cách dạy robot học màu đỏ: đặt cảm biến lên giấy đỏ, chạy **đặt biến** `mau_do` **thành** (cảm biến màu). Từ đó dùng "đang thấy màu (mau_do)". Tắt robot là robot quên màu, nên mỗi lần chạy phải học lại.

## Ví dụ

**Đi một hình vuông:**

> khởi tạo Vision Bot
> lặp lại 4 lần:
>   di chuyển tới 30 cm tốc độ 50
>   quay phải 90 độ tốc độ 50

**Dừng trước vật:**

> khởi tạo Vision Bot
> di chuyển tới tốc độ 40
> lặp lại cho đến khi (cảm biến khoảng cách < 20 cm): (để trống)
> dừng

**Nút dừng khẩn cấp:** thêm sự kiện **khi nhấn nút BOOT** → **dừng**. Bấm nút BOOT trên mạch là robot dừng, kể cả khi đang đi.

## Robot không chạy như ý?

Mở cửa sổ terminal của app và đọc dòng bắt đầu bằng `VisionBot:`. Dòng đó cho biết lí do, ví dụ `dừng vì bánh trái bị chặn` hay `không thấy cảm biến khoảng cách`. Nhờ giáo viên nếu chưa hiểu.
