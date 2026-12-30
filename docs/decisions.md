# Thư viện Vision Bot cho M2.1: ghi chép grill

Mục tiêu (Thắng, 21/12/2026): viết lại thư viện của Thuận (`visionbot_espcam`) cho VisionBot-M2.1, đơn giản hoá lệnh, tham khảo cách thiết kế lệnh của Rover, không cần khối setup encoder (thư viện tự chạy setup).

## Dữ kiện đã tra

- Rover (`AITT-VN/yolobit_extension_rover`): khoảng 20 khối, không khối khởi tạo; câu dạng "[icon] di chuyển [tới/lùi/quay trái/quay phải] với tốc độ (0-100) [trong N giây]", "quay động cơ trái _ phải _", "dừng di chuyển"; cân chỉnh bằng "lưu tỉ lệ tốc độ vào bộ nhớ" chạy một lần.
- Thư viện Thuận: 73 khối; nhóm encoder bắt HS đặt "Khởi tạo động cơ encoder E1 bánh TRÁI đảo chiều RPM PPR tỉ số truyền" hai lần và "Khởi tạo cảm biến góc, calib N mẫu"; có khối PID HS không cần.
- 5 GA M2.1 (`bai-giang/VisionBot-M2.1/`) dùng: khởi tạo encoder và cảm biến góc, "[hướng] tốc độ ? RPM trong ? giây", "Quay bánh trái ? phải ? RPM", "[xoay] tốc độ ? RPM góc ? độ rồi dừng", Dừng động cơ, line 5 mắt, cảm biến màu, "Động cơ M4 … trong N giây" (càng kẹp), siêu âm D7/D8. Bài 1 dạy "RPM, thời gian và quãng đường".
- Clone `visionbot_espcam` ở nhánh `fix/motion-control`: sửa 20 lỗi chuyển động (`docs/motion-control.md`), chưa merge vào `origin/main`, chưa chạy trên robot.

## Quyết định

Nguyên tắc (Thắng, 21/12, sau Q12): tập trung vào lệnh, không lấy bài học làm lí do; bài học chỉnh theo lệnh sau. Các ghi chú "kéo theo sửa bài" ở dưới chỉ để tham khảo.

- **Q1 Hình thức (21/12):** extension mới, repo riêng, chỉ cho M2.1. Dùng lại driver Python của Thuận (động cơ, cảm biến góc, line, màu), viết lại toàn bộ phần khối lệnh. File Python đặt tên khác `visionbot.py` (ví dụ `vbot.py`) để không ghi đè thư viện của Thuận khi nạp cả hai. Thư viện của Thuận giữ nguyên cho M2.2, M3 (camera, tracking, gamepad).

- **Q2 Phạm vi (21/12):** gồm di chuyển, cảm biến và càng kẹp (càng kẹp Thắng thêm ngay sau câu trả lời); lệnh thiết kế theo Rover. Yêu cầu thêm: tận dụng encoder nhiều hơn để đi và xoay chính xác hơn. Ví dụ: pin yếu, động cơ không đủ lực thì thư viện đọc encoder, thấy bánh chậm, tăng điện cho đến khi bánh quay đúng.

- **Q3 Cách xoay và đi thẳng (21/12):** kết hợp encoder và cảm biến góc.
  - Encoder điều khiển từng bánh theo tốc độ đặt; bánh chậm (pin yếu, kẹt) thì tự tăng duty.
  - Khi xoay, cảm biến góc quyết định lúc dừng: hãm sớm trước đích rồi nhích từng xung ngắn tới khi sai dưới khoảng 1°.
  - Khi đi thẳng N cm, encoder đo quãng đường và bù điện từng bánh, cảm biến góc giữ hướng.
  - Bánh bị chặn hẳn thì dừng sau thời gian tối đa và in lí do.
  - Nền: chế độ `position` của `fix/motion-control` cùng cách xoay đã đo ngày 14/10 trong `rnd/tools/main_ble.py`.

  - Thắng hỏi encoder có đáng tin hơn không, sợ cảm biến góc dễ sai; chốt: làm cả hai, chọn theo điều kiện. Cách chia việc:
    - Đi thẳng: encoder đo quãng đường, cảm biến góc giữ hướng.
    - Xoay: cảm biến góc quyết định lúc dừng (bánh trượt, encoder sai hàng chục độ), encoder lo cấp điện cho bánh.
    - Dự phòng: cảm biến góc hỏng thì tự chuyển sang xoay chỉ bằng encoder (có hệ số bù trượt) và in cảnh báo. Coi là hỏng khi số đọc không cập nhật, nhảy bất thường, hoặc lệch quá xa so với góc tính từ encoder.
- **Q4 Khởi tạo (21/12):** chỉ một khối "khởi tạo Vision Bot". Thay cho hai khối khởi tạo encoder và khối khởi tạo cảm biến góc.

- **Q5 Khối khởi tạo (21/12):** "khởi tạo Vision Bot bánh trái [E1] bánh phải [E2]". HS chọn cổng cho từng bánh, mặc định E1 trái, E2 phải. Thắng không phản đối phần còn lại của đề xuất, nên giữ:
  - Calib cảm biến góc khoảng 1 giây, LED báo trong lúc calib; robot bị động thì tự calib lại.
  - Vòng đọc góc chạy nền.
  - Line, màu, siêu âm, càng tự khởi tạo ở lần dùng đầu tiên.
  - Quên khối khởi tạo thì khối di chuyển đầu tiên tự khởi tạo và in nhắc.
  - Chiều quay: thư viện tự đảo bánh phải theo bên đã chọn, không có ô đảo chiều. Bỏ khối "cài đặt robot" nâng cao vì cổng đã chọn ngay trên khối khởi tạo.

- **Q6 Đơn vị (21/12):** tốc độ 0–100 như Rover; dùng encoder để đi theo cm và xoay theo độ. Bên trong vẫn là RPM, 100 = tốc độ tối đa an toàn, encoder giữ tốc độ. Bộ khối di chuyển dự kiến:
  - "di chuyển [tới/lùi] [30] cm tốc độ 50"
  - "quay [trái/phải] [90] độ tốc độ 50"
  - "di chuyển [tới/lùi/quay trái/quay phải] tốc độ 50 trong [2] giây"
  - "di chuyển [...] tốc độ 50" (chạy mãi)
  - "bánh trái [_] bánh phải [_]" (-100 đến 100)
  - "dừng"
  - Kéo theo phải sửa: kiến thức bài 1 ("RPM, thời gian, quãng đường" thành "encoder đếm vòng nên đi đúng số cm"), 5 GA M2.1, chương trình mẫu `demo/chuong-trinh-sa-ban/sb-m21-b*.xml`.

- **Q7 Khối đọc số (21/12):** thêm ở cuối mục Di chuyển:
  - "quãng đường đã đi (cm)": khối trả về giá trị, trung bình encoder hai bánh.
  - "góc quay của robot (độ)": khối trả về giá trị, đọc từ cảm biến góc.
  - "đặt lại quãng đường và góc về 0": khối lệnh.
  - Dùng cho bảng góc thật ở bài 1 (đặt lại, quay 90 độ, in góc, lặp 5 lần) và để so quãng đường encoder với thước.
  - "quay N độ" chỉ quay tại chỗ (hai bánh ngược chiều); rẽ cong thì dùng "bánh trái _ bánh phải _".

- **Q8 Càng kẹp (21/12):** một khối "[mở/đóng] càng" (Thắng sửa sau Q10: gộp hai khối thành một, chọn mở hay đóng trong danh sách thả xuống), không có ô nhập số, càng tự dừng.
  - Nền: cách tự dừng của R&D ngày 13/10 (`rnd/tools/cang_tu_dung.py`). Đo độ rung IMU mỗi 100 ms; hai lần liên tiếp dưới 0,009 g thì coi là bị ghì và cắt điện; tối đa 3,5 giây.
  - Rủi ro: ngưỡng mới đo trên một robot; chỉ đúng khi robot đứng yên.
  - Kéo theo: bài 4 đổi phần kiến thức "mở, đóng theo thời gian". Cần đo ngưỡng rung trên nhiều robot. R&D có tài liệu công tắc hành trình cho càng (`rnd/notes/so-do-limit-switch-cang.html`, `mo-phong-limit-switch-cang.html`) nếu đo rung không ổn.
  - **Thắng, 24/12:** "thêm lệnh khởi tạo càng ở cổng Mx. Nếu không khởi tạo thì mặc định là M3. Chiều quay của càng hiện tại cũng bị ngược". Thêm khối "khởi tạo càng ở cổng [M1/M2/M3/M4]" đứng đầu mục Càng kẹp (chọn sẵn M3); không có khối thì càng ở M3 (trước đó thư viện cứng ở M4).
  - Chiều quay, theo quan sát của Thắng trên robot đang test ngày 24/12: khối "mở" ra đóng và ngược lại. Nay mở là duty âm, đóng là duty dương, cho mọi cổng. Số đo 13/10 trong `rnd` (+ là mở, trên M4) không còn đúng với robot này. Bản đã đảo CHƯA chạy trên robot; M1, M2 có quay cùng chiều với M3, M4 hay không cũng chưa đo.
  - **Thắng, 29/12:** càng chạy theo giây, **thay cách tự dừng theo độ rung IMU** ở trên. Khối thành "[mở/đóng] càng trong (2) giây" (tiếng Việt `%1 %2 càng trong %3 giây`, ô `SECONDS`, giá trị mẫu 2), sinh `await robot.gripper('open', 2)`. Càng chạy đúng số giây rồi tắt, tối đa 5 giây; 0 hay số âm thì không chạy; giá trị không phải số thì không chạy, in nhắc. Khối đã lưu từ trước mở được và nhận 2 giây. Bỏ ngưỡng 0,009 g, nhánh chạy theo thời gian khi không có IMU và nhịp nhích 0,3 giây. Số 2 giây là **tạm, chưa chạy trên robot** (R&D đo 13/10 trên M4, 7,2 V: mở khoảng 2,2 giây, đóng khoảng 2,3 giây). Giữ nguyên khối chọn cổng, chiều quay, mức điện 60%.

- **Q9 Càng khi robot đang chạy (21/12):** càng chỉ chạy khi robot đứng yên.
  - Cách hiểu (chưa hỏi lại): khối "mở càng" hay "đóng càng" tự dừng hai bánh, chờ robot đứng yên, rồi mới chạy càng và đo rung để tự dừng. Vì vậy không cần nhánh chạy theo thời gian khi bánh đang quay.
  - Giữ theo đề xuất, Thắng không phản đối: khối chờ càng xong mới chạy khối tiếp; giới hạn cứng 3,5 giây; nhớ trạng thái càng, gọi lại cùng lệnh thì chỉ siết một nhịp ngắn.
  - **Thắng, 29/12:** càng chạy theo giây (Q8), **thay cách tự dừng** ở trên: không còn đo rung, giới hạn 3,5 giây thành tối đa 5 giây, không nhớ trạng thái càng, gọi lại cùng lệnh thì chạy đủ số giây. Vẫn dừng hai bánh và chờ robot đứng yên trước khi chạy càng; khối vẫn chờ càng xong; "dừng" và nút Dừng của app vẫn cắt càng ngay.

- **Q10 Line 5 mắt (21/12):** làm như khối line của Rover (`rover_line_sensor_read_all`, `rover_line_sensor_read_single`), mở rộng từ 4 lên 5 mắt:
  - "[icon] cảm biến line phát hiện S1 [ảnh] S2 [ảnh] S3 [ảnh] S4 [ảnh] S5 [ảnh]": trả về đúng/sai. Mỗi mắt có danh sách thả xuống chọn ảnh thấy vạch hoặc không thấy (hai trạng thái như Rover, không có "bất kì").
  - "[icon] cảm biến line đọc giá trị [S1…S5]": trả về giá trị của một mắt.
  - Không có khối bật cảm biến (tự khởi tạo lần đọc đầu); không có khối analog, không có khối LED trắng.

- **Q11 Siêu âm (21/12):** hai khối như Rover. Thư viện tự dò chân, không có ô chọn chân.
  - Khối:
    - "đọc cảm biến khoảng cách (cm)": trả về số.
    - "cảm biến khoảng cách [< / >] [N] cm": trả về đúng/sai.
  - Tự dò chân (theo cách R&D đã làm ngày 14/10, `rnd/notes/pid-quay-2026-10-14.md` mục j1):
    - Phát xung Trig 10 µs trên từng chân, đo Echo trên các chân còn lại.
    - Bỏ qua I2C, UART camera D3/D4, BOOT, LED RGB, D0/D1 (PSRAM).
    - Thử D7/D8 trước, rồi D8/D7 (cắm ngược), sau cùng mới quét các cặp khác.
    - Chỉ dò ở lần đọc đầu; cặp tìm được lưu vào bộ nhớ.
  - Trả về 999 khi đo hỏng hoặc không thấy cảm biến; không thấy cảm biến thì in nhắc một lần.

- **Q12 Cảm biến màu (21/12):** robot học màu bằng cách lưu màu vào biến. Ba khối do Thắng đặt:
  - "cảm biến màu": trả về giá trị màu (đọc nhiều lần lấy trung bình); HS lưu vào biến bằng khối "đặt biến".
  - "đang thấy màu [ô gắn giá trị]": trả về đúng/sai; so màu đang đọc với giá trị gắn vào (thường là biến đã lưu), ngưỡng mặc định.
  - "đang thấy màu [đỏ/xanh lá/xanh dương]": trả về đúng/sai; danh sách thả xuống 3 màu R, G, B có sẵn, không cần học.
  - LED trắng tự bật; không có khối hiệu chỉnh, không có khối đọc từng kênh số thô.
  - Giới hạn: màu trong biến mất khi khởi động lại; hai màu học gần nhau có thể cùng báo đúng.

- **Q13 Toolbox (21/12):** theo Rover.
  - Một nhóm "VISION BOT", màu riêng; khối khởi tạo trên cùng.
  - Chia mục bằng nhãn: Di chuyển, Càng kẹp, Line 5 mắt, Siêu âm, Màu.
  - Mỗi khối có icon nhỏ đầu câu: robot, càng, mắt line, sóng, giọt màu.
  - Toolbox có giá trị mẫu sẵn: tốc độ 50, 30 cm, 90 độ.
  - Tiếng Việt, động từ trước, tooltip một dòng; có kèm `en.js`.
  - **Thắng, 29/12:** khối càng thành "[mở/đóng] càng trong (2) giây" (Q8), **thay khối tự dừng không có ô số**; toolbox có giá trị mẫu 2 giây. Ba khối màu đổi icon giọt màu thành bảng pha màu (`images/palette.svg`).

- **Q14 Chờ và dừng (21/12):**
  - Khối có điểm kết thúc (N cm, N độ, N giây, [mở/đóng] càng): chờ xong mới chạy khối sau, kết thúc thì phanh.
  - Khối chạy mãi ("di chuyển [...] tốc độ", "bánh trái _ bánh phải _"): không chờ, giữ tốc độ tới khi có lệnh di chuyển khác hoặc "dừng".
  - "dừng": phanh ngay rồi nhả, không giữ cứng bánh.
  - Sửa 24/12 (L12): "N giây" và "dừng" khi robot đi thẳng nhanh hơn 130 độ bánh/giây thì giảm tốc trong vòng chạy (gyro giữ hướng) rồi mới phanh; so với phanh gấp robot trôi thêm khoảng 4 cm (tốc độ 30), 9 cm (tốc độ 50), tối đa 15 cm ở mọi tốc độ, theo mô phỏng. Nút Dừng của app, bánh bị chặn, hết giờ, lỗi I2C, quay và "N cm" vẫn phanh ngay. `docs/step1-motion-core.md`, mục "Dừng êm khi hết giờ và khi gọi `stop()`".
  - "dừng" cắt được mọi khối đang chạy, kể cả gọi từ khối sự kiện "khi nhấn nút BOOT"; khối bị cắt kết thúc ngay.
  - Lệnh mới thay lệnh cũ, không chạy chồng.

- **Q15 Thang tốc độ (21/12):**
  - 100 ≈ 200 RPM (≈ 68 cm/giây; động cơ danh định 300 RPM, PPR 6, tỉ số 48, bánh 65 mm). Đây là số tạm: chốt sau khi đo lúc pin yếu (≈ 6,8 V), sao cho pin yếu vẫn đạt và encoder còn dư lực để bù.
  - Tốc độ nhỏ (10) vẫn quay được: encoder tự vượt vùng chết 30–35% duty.
  - Quay N độ tự giảm tốc khi gần đích, dù HS chọn tốc độ 100.
  - Bổ sung sau Q16: tốc độ 1–2 vẫn phải chạy. Bám theo góc encoder (chế độ `position`), không dùng PID tốc độ: góc tham chiếu tăng chậm, bánh tụt lại thì duty tăng dần tới khi bánh nhúc nhích. 1% ≈ 2 RPM ≈ 12 độ bánh/giây, encoder 288 xung/vòng (6 × 48) ≈ 10 xung/giây, nên đo được (số dự tính lúc chốt; đo 24/12 là khoảng 1.092 xung X4 mỗi vòng, `docs/gearbox.md` mục 2). Rủi ro: chạy giật (dính rồi trượt); cần đo trên robot.
  - Kẹp 0–100; khối có chọn hướng lấy trị tuyệt đối khi gặp số âm; "bánh trái _ bánh phải _" nhận -100 đến 100.

- **Q16 Repo (21/12):** `kdi-curriculum/visionbot-basic`, public (OhStem cài extension bằng link GitHub). Chưa tạo; Thắng là admin org. Clone trên máy: `~/projects/visionbot/visionbot-basic/` (git riêng). Tên file Python khác thư viện Thuận để không ghi đè (tên cụ thể chốt khi viết).

- **Q17 Thứ tự làm, cách thử (21/12):** ba bước, không cần Thuận xem lại.
  1. Lõi chuyển động bằng Python, chưa làm khối. Nền: nhánh `fix/motion-control` và cách xoay đã đo 14/10. Nạp qua BLE bằng `rnd/tools`. Bộ đo:
     - tốc độ 1, 2, 10, 50, 100;
     - đi 30 và 100 cm;
     - quay 90°, 180°, 360°, mỗi góc 5 lần;
     - lặp lại các phép đo trên lúc pin đầy và lúc pin yếu;
     - chặn bánh bằng tay;
     - giả cảm biến góc hỏng để thử chuyển sang encoder.
  2. Càng tự dừng (đo ngưỡng rung trên ít nhất 2 robot), dò chân siêu âm, học màu, line 5 mắt. (Từ 29/12 càng chạy theo giây, Q8: đo số giây thay cho ngưỡng rung.)
  3. Làm khối (`definition.js`, `toolbox.xml`, `vi.js`, `en.js`), cài vào app OhStem từ repo, chạy thử bằng chính các khối.
  - Bước 1 và 2 cần robot bật, đặt trong tầm Bluetooth của máy chủ (máy chủ có controller BT, không có robot cắm USB). Kiro viết code, Claude kiểm số đo.

- **Q18 Mức nghiệm thu (21/12):** đo bằng thước và thước đo góc trên sàn sa bàn, cả lúc pin đầy (≈ 8 V) lẫn pin yếu (≈ 6,8 V).
  - Đi thẳng:
    - 30 cm: sai ±1 cm.
    - 100 cm: sai ±2 cm, lệch ngang tối đa 3 cm.
  - Quay tại chỗ:
    - 90° và 180°: sai cuối ±2°. Không đặt giới hạn thời gian (Thắng bỏ mức "xong trong 3 giây").
    - 360°: sai ±3°.
  - Tốc độ thấp:
    - Tốc độ 1 và 2: cả hai bánh đều quay, không bánh nào đứng yên quá 1 giây.
    - Tốc độ 10: lệch tốc độ tối đa 20%.
  - Pin: cùng một lệnh, kết quả pin yếu và pin đầy chênh nhau không quá các mức trên.

- **Q19 Nhóm lệnh debug (24/12, Thắng):** "Thêm Nhóm lệnh debug vào thư viện. Để quay bánh theo số vòng. (robot không di chuyển). Xem số pin". Nhãn mới cuối toolbox "Kiểm tra (debug)": khối "quay bánh [trái/phải/cả hai] [tới/lùi] [10] vòng tốc độ [30]" và khối giá trị "điện áp pin (V)". Cách hiểu (chưa hỏi lại): robot được kê bánh khỏi mặt bàn, khối chỉ quay bánh, không giữ hướng, không tính vào quãng đường. Chi tiết: `docs/step1-motion-core.md`, mục "Nhóm kiểm tra phần cứng".

- **Q20 Tốc độ đặt riêng, mỗi loại lệnh một icon (30/12, Thắng duyệt bản nháp):**
  - Tốc độ đặt bằng khối "đặt tốc độ (50)" (kiểu VEX, SPIKE), thay ô tốc độ trong từng khối (thay phần tốc độ của Q6). Không đặt thì là 50. Khối hai bánh và khối quay bánh theo vòng giữ tốc độ riêng. Bốn khối cũ bỏ khỏi toolbox nhưng vẫn mở và chạy được trong chương trình đã lưu.
  - Mỗi loại lệnh một icon (thay ý "icon robot" của Q13).
  - Hướng trong ô chọn là ảnh mũi tên như khối xBot trong app OhStem; riêng quay dùng mũi tên vòng (↻ phải, ↺ trái) vì robot quay tại chỗ.
  - Chữ trên khối theo bản nháp đã duyệt; nhãn "Kiểm tra (debug)" thành "Kiểm tra robot".
  - Bỏ mã "M2.1" ở chỗ người dùng thấy (mô tả extension, README, poster).
  - Tên thư viện CHƯA chốt: giữ "VISION BOT".

## Dữ kiện thêm (tra sau Q2)

- 14/10 đã đo, đã sửa lệnh xoay trong `rnd/tools/main_ble.py` (`rnd/notes/pid-quay-2026-10-14.md`): lố trung bình giảm từ 11,8 đến 23,8 độ xuống còn 0,5 đến 2,0 độ; mỗi lần xoay 90 độ mất 2,1 đến 2,6 giây. Nguyên nhân lố: duty bị kẹp ở mức sàn 30 đến 35%, robot tăng tốc rồi trôi theo quán tính. Pin đầy cũng không chữa được lố.
- Bánh trượt nhiều khi xoay tại chỗ: xoay 90 độ, bánh quay 290 đến 450 độ trong khi lý thuyết là 225 độ, có lần một bánh gần đứng yên. Vì vậy chỉ đếm encoder thì không xoay đúng góc được; góc phải lấy từ cảm biến góc.
- Nhánh `fix/motion-control` có chế độ `speed_control('position')`: mỗi bánh bám theo một góc encoder tham chiếu, đi chậm thì tự tăng duty. Đúng ý "bù điện theo encoder", nhưng chưa chạy thử trên robot.

## Trạng thái

Grill xong 21/12/2026 (Q1 đến Q18), chờ Thắng xác nhận đã thống nhất. Đã làm tới đâu, đã chạy trên robot chưa: `docs/completeness.md` (rà 22/12). Câu kĩ thuật tự chốt khi làm: tên file Python và tên hàm, ngưỡng so màu, cách lưu cặp chân siêu âm và tham số robot vào bộ nhớ.
