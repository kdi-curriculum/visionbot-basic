from vbot import *
from yolo_uno import *
import time

# Dò line "quét rồi đi" (họ B, docs/research/line-follow.md): lf_scan7 của phiên 21/12 (quét lệch về phía cua),
# thêm: tới cuối lượt cuối cũng đi thêm EYE cm cho trục tới điểm cuối; BIAS = 0 là cách quét của lf_scan5.
# Đi thẳng theo mắt; mất vạch hay lệch nhiều thì dừng, quay tại chỗ tới khi mắt giữa thấy vạch, đi STEP cm.
SP = 20        # tốc độ đi thẳng
K = 6          # hệ số lái trên đoạn thẳng
STEP = 6       # cm mỗi bước sau khi quét
TURN = 25      # tốc độ quay khi quét
SCAN = 50      # góc quét tối đa mỗi bên (độ)
WIDE = 4       # vạch ngang rộng tối đa (cm); rộng hơn là ra khỏi đường
EYE = 15       # cảm biến dò line cách trục bánh (cm)
LEGS = 2       # số lượt (1 lượt = tới cuối đường)
MAX_CM = 600   # quãng đường tối đa (an toàn)
BIAS = 1       # 1: trong cua quét NEAR độ về phía cua, FAR độ phía ngoài (lf_scan7); 0: quét đều SCAN độ (lf_scan5)
NEAR = 60
FAR = 20

def eyes():
    return robot._line5().values()

def err(v):
    return (v[3] + 2 * v[4]) - (v[1] + 2 * v[0])

def centered(v):
    return v[2] == 1 and v[0] == 0 and v[4] == 0

async def scan(side, max_deg):
    a0 = robot.angle()
    if side > 0:
        await robot.set_wheels(TURN, -TURN)
    else:
        await robot.set_wheels(-TURN, TURN)
    t0 = time.ticks_ms()
    while not centered(eyes()):
        if abs(robot.angle() - a0) > max_deg or time.ticks_diff(time.ticks_ms(), t0) > 4000:
            await robot.stop()
            return None
        await asleep_ms(3)
    await robot.stop()
    return robot.angle() - a0

async def look(side, curve):
    # trả về góc lệch so với hướng ban đầu (độ, phải dương), hoặc None.
    # Trong cua (curve=True): quét rộng 60° về phía cua, chỉ 20° về phía ngoài (tránh bắt nhầm mép thảm).
    side = 1 if side > 0 else -1
    v = eyes()
    if centered(v):
        return 0
    e = err(v)
    if e != 0 and not (curve and BIAS):
        side = 1 if e > 0 else -1
    near, far = (NEAR, FAR) if (curve and BIAS) else ((35, 35) if BIAS else (SCAN, SCAN))
    d = await scan(side, near)
    if d is not None:
        return d
    d = await scan(-side, near + far)
    if d is None:
        await robot.turn_angle('left' if side > 0 else 'right', far, TURN)  # về hướng cũ
        return None
    return side * near + d

async def follow():
    robot.reset_distance_angle()
    legs = 0
    side = -1
    wide_at = None
    wide_end = -99
    scans = 0
    curve = False
    last_scan = 0
    while legs < LEGS:
        dist = robot.distance()
        if dist > MAX_CM:
            print('LF quá quãng đường'); break
        v = eyes(); n = sum(v); e = err(v)
        end = False
        if n >= 4:
            if wide_at is None:
                wide_at = dist
            if dist - wide_at > WIDE:
                await robot.stop()
                print('LF vạch rộng quá %d cm ở %.1f cm: ra khỏi đường' % (WIDE, dist)); break
            await robot.move('forward', SP)
            await asleep_ms(3)
            continue
        if wide_at is not None:
            wide_end = dist
            wide_at = None
        if n == 0 or abs(e) >= 2:
            await robot.stop()
            if n == 0 and dist - wide_end < 6:
                d = None  # vừa qua vạch ngang rồi hết vạch: chữ T cuối đường
            else:
                d = await look(side if curve else (e if e != 0 else side), curve)
                if d is None and curve and BIAS:
                    await robot.move_distance('backward', STEP, SP)
                    d = await look(side, True)
                    print('  lùi %d cm quét lại -> %s' % (STEP, d))
            print('Q %.1fcm %s -> %s' % (dist, v, d))
            if d is None:
                legs += 1
                print('LF cuối đường, lượt %d, %.1f cm' % (legs, robot.distance()))
                await robot.move_distance('forward', EYE, SP)   # trục bánh tới điểm cuối
                if legs >= LEGS:
                    break
                await robot.turn_angle('right', 180, 30)
                curve = False
                if await look(side, False) is None:
                    print('LF quay đầu xong không thấy vạch'); break
                wide_end = -99
                continue
            if d != 0:
                side = 1 if d > 0 else -1
            if abs(d) >= 15 and BIAS:
                curve = True
            scans += 1
            await robot.move_distance('forward', STEP, SP)
            last_scan = robot.distance()
        else:
            if dist - last_scan > 8:
                curve = False
            await robot.set_wheels(SP + K * e, SP - K * e)
        await asleep_ms(3)
    await robot.stop()
    print('LF kết thúc: lượt %d, quét %d lần, %.1f cm' % (legs, scans, robot.distance()))

async def setup():
    print('App started')
    await robot.setup(E1, E2)
    create_task(follow())

async def main():
    await setup()
    while True:
        await asleep_ms(100)

run_loop(main())
