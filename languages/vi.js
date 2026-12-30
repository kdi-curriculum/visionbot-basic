// VISION BOT (visionbot-basic): Vietnamese texts. Block design: docs/decisions.md Q4-Q15, docs/step3-blocks.md.
Blockly.Msg.VBOT_FORWARD = "tới";
Blockly.Msg.VBOT_BACKWARD = "lùi";
Blockly.Msg.VBOT_LEFT = "trái";
Blockly.Msg.VBOT_RIGHT = "phải";
Blockly.Msg.VBOT_TURN_LEFT = "quay trái";
Blockly.Msg.VBOT_TURN_RIGHT = "quay phải";

Blockly.Msg.VBOT_SETUP = "%1 khởi tạo Vision Bot bánh trái %2 bánh phải %3";
Blockly.Msg.VBOT_SETUP_TOOLTIP = "Chọn cổng hai bánh, hiệu chỉnh cảm biến góc khoảng 1 giây (để robot đứng yên).";
Blockly.Msg.VBOT_SET_SPEED = "%1 đặt tốc độ %2";
Blockly.Msg.VBOT_SET_SPEED_TOOLTIP = "Tốc độ 0-100 cho các lệnh di chuyển và quay phía sau; không đặt thì là 50.";
Blockly.Msg.VBOT_MOVE_CM = "%1 di chuyển %2 %3 cm";
Blockly.Msg.VBOT_MOVE_CM_TOOLTIP = "Đi thẳng đúng số cm (encoder đo quãng đường) ở tốc độ đã đặt; đi xong mới chạy khối sau.";
Blockly.Msg.VBOT_TURN = "%1 quay %2 %3 độ";
Blockly.Msg.VBOT_TURN_TOOLTIP = "Quay tại chỗ đúng số độ (cảm biến góc) ở tốc độ đã đặt; quay xong mới chạy khối sau.";
Blockly.Msg.VBOT_MOVE_SECONDS = "%1 di chuyển %2 trong %3 giây";
Blockly.Msg.VBOT_MOVE_SECONDS_TOOLTIP = "Đi hoặc quay trong số giây ở tốc độ đã đặt, hết giờ thì dừng.";
Blockly.Msg.VBOT_MOVE_START = "%1 bắt đầu di chuyển %2";
Blockly.Msg.VBOT_MOVE_START_TOOLTIP = "Đi hoặc quay mãi ở tốc độ đã đặt, tới khi có lệnh di chuyển khác hoặc dừng.";

Blockly.Msg.VBOT_MOVE_DISTANCE = "%1 di chuyển %2 %3 cm tốc độ %4";
Blockly.Msg.VBOT_MOVE_DISTANCE_TOOLTIP = "Đi thẳng đúng số cm (encoder đo quãng đường), tốc độ 0-100; đi xong mới chạy khối sau.";
Blockly.Msg.VBOT_TURN_ANGLE = "%1 quay %2 %3 độ tốc độ %4";
Blockly.Msg.VBOT_TURN_ANGLE_TOOLTIP = "Quay tại chỗ đúng số độ (cảm biến góc), tốc độ 0-100; quay xong mới chạy khối sau.";
Blockly.Msg.VBOT_MOVE_TIME = "%1 di chuyển %2 tốc độ %3 trong %4 giây";
Blockly.Msg.VBOT_MOVE_TIME_TOOLTIP = "Di chuyển theo hướng đã chọn trong số giây, tốc độ 0-100, hết giờ thì dừng.";
Blockly.Msg.VBOT_MOVE = "%1 di chuyển %2 tốc độ %3";
Blockly.Msg.VBOT_MOVE_TOOLTIP = "Di chuyển mãi theo hướng đã chọn, tốc độ 0-100, tới khi có lệnh di chuyển khác hoặc dừng.";
Blockly.Msg.VBOT_SET_WHEELS = "%1 quay bánh trái %2 bánh phải %3";
Blockly.Msg.VBOT_SET_WHEELS_TOOLTIP = "Đặt tốc độ riêng từng bánh, từ -100 đến 100 (số âm là quay lùi), chạy mãi.";
Blockly.Msg.VBOT_STOP = "%1 dừng";
Blockly.Msg.VBOT_STOP_TOOLTIP = "Phanh rồi nhả hai bánh, cắt mọi lệnh đang chạy (kể cả càng).";
Blockly.Msg.VBOT_DISTANCE = "%1 quãng đường đã đi (cm)";
Blockly.Msg.VBOT_DISTANCE_TOOLTIP = "Số cm robot đã đi tính từ lúc khởi tạo hoặc đặt lại, đi lùi thì giảm.";
Blockly.Msg.VBOT_ANGLE = "%1 góc đã quay (độ)";
Blockly.Msg.VBOT_ANGLE_TOOLTIP = "Số độ robot đã quay tính từ lúc khởi tạo hoặc đặt lại, quay phải là số dương.";
Blockly.Msg.VBOT_RESET = "%1 đặt lại quãng đường và góc về 0";
Blockly.Msg.VBOT_RESET_TOOLTIP = "Đưa quãng đường đã đi và góc quay của robot về 0.";

Blockly.Msg.VBOT_SETUP_GRIPPER = "%1 khởi tạo càng ở cổng %2";
Blockly.Msg.VBOT_SETUP_GRIPPER_TOOLTIP = "Chọn cổng cắm động cơ càng; không có khối này thì càng ở cổng M3.";
Blockly.Msg.VBOT_OPEN = "mở";
Blockly.Msg.VBOT_CLOSE = "đóng";
Blockly.Msg.VBOT_GRIPPER = "%1 %2 càng trong %3 giây";
Blockly.Msg.VBOT_GRIPPER_TOOLTIP = "Dừng robot rồi mở hoặc đóng càng trong số giây đã nhập (tối đa 5 giây), hết giờ thì tắt động cơ càng.";

Blockly.Msg.VBOT_LINE_SEEN = "thấy vạch";
Blockly.Msg.VBOT_LINE_NONE = "không thấy vạch";
Blockly.Msg.VBOT_LINE_DETECT = "%1 thấy vạch %2 %3 %4 %5 %6";
Blockly.Msg.VBOT_LINE_DETECT_TOOLTIP = "Đúng khi 5 mắt line (từ S1 đến S5) thấy đúng như hình đã chọn (chấm đen: thấy vạch).";
Blockly.Msg.VBOT_LINE_READ = "%1 mắt %2 thấy vạch";
Blockly.Msg.VBOT_LINE_READ_TOOLTIP = "1 (đúng) khi mắt line đã chọn thấy vạch, 0 (sai) khi thấy nền.";

Blockly.Msg.VBOT_SONAR_READ = "%1 khoảng cách phía trước (cm)";
Blockly.Msg.VBOT_SONAR_READ_TOOLTIP = "Khoảng cách tới vật phía trước (cm), 999 khi không đo được.";
Blockly.Msg.VBOT_SONAR_COMPARE = "%1 vật phía trước %2 %3 cm";
Blockly.Msg.VBOT_SONAR_COMPARE_TOOLTIP = "So khoảng cách tới vật phía trước với số cm đã nhập.";
Blockly.Msg.VBOT_NEARER = "gần hơn";
Blockly.Msg.VBOT_FARTHER = "xa hơn";

Blockly.Msg.VBOT_RED = "đỏ";
Blockly.Msg.VBOT_GREEN = "xanh lá";
Blockly.Msg.VBOT_BLUE = "xanh dương";
Blockly.Msg.VBOT_COLOR_READ = "%1 màu đang thấy";
Blockly.Msg.VBOT_COLOR_READ_TOOLTIP = "Màu cảm biến đang thấy; lưu vào biến để robot học màu.";
Blockly.Msg.VBOT_COLOR_IS = "%1 đang thấy màu giống %2";
Blockly.Msg.VBOT_COLOR_IS_TOOLTIP = "Đúng khi màu đang thấy gần với màu gắn vào (thường là biến đã lưu từ khối 'màu đang thấy').";
Blockly.Msg.VBOT_COLOR_IS_BUILTIN = "%1 đang thấy màu %2";
Blockly.Msg.VBOT_COLOR_IS_BUILTIN_TOOLTIP = "Đúng khi cảm biến đang thấy màu đã chọn, không cần học trước.";

Blockly.Msg.VBOT_BOTH = "cả hai";
Blockly.Msg.VBOT_TURN_WHEEL = "%1 quay bánh %2 %3 %4 vòng tốc độ %5";
Blockly.Msg.VBOT_TURN_WHEEL_TOOLTIP = "Kê bánh khỏi mặt bàn trước! Chỉ quay bánh đã chọn đúng số vòng theo encoder, tốc độ 0-100; quay xong mới chạy khối sau.";
Blockly.Msg.VBOT_BATTERY = "%1 điện áp pin (V)";
Blockly.Msg.VBOT_BATTERY_TOOLTIP = "Điện áp pin: dưới 6,5 V là pin yếu, gần 0 là chưa bật công tắc pin, -1 là không đọc được mạch động cơ.";
