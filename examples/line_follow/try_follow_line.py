from vbot import *
from yolo_uno import *

# Chạy thử lệnh follow_line của thư viện: một lượt từ đầu vạch tới hết vạch, in kết quả và quãng đường.
# Đặt trục bánh trên vạch, mũi xe theo vạch. Cần vbot.py có follow_line trên robot.
SP = 20        # tốc độ
EYE = 16.1     # cm, hàng mắt cách trục bánh (giá mới: 4.5)
UNTIL = 'end'  # 'end', 'cross' hoặc số cm


async def run():
    robot.p['line_eye_cm'] = EYE
    robot.p['line_log'] = True
    await asleep_ms(500)
    robot.reset_distance_angle()
    result = await robot.follow_line(SP, UNTIL)
    if result == 'end':
        print('LF cuối đường, lượt 1, %.1f cm' % robot.distance())
    print('LF kết thúc: %s, quãng đường %.1f cm, góc %.0f độ' % (result, robot.distance(), robot.angle()))


async def setup():
    print('App started')
    await robot.setup(E1, E2)
    create_task(run())


async def main():
    await setup()
    while True:
        await asleep_ms(100)

run_loop(main())
