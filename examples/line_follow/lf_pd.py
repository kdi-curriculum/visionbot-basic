from vbot import *
from yolo_uno import *
import math
import time

# Dò line PD (họ A, docs/research/line-follow.md): lái theo độ lệch của 5 mắt như lf2 (bánh SP ± K·lệch, thêm D),
# đi "1 vòng": tới cuối đường, quay đầu, chạy về.
# - Lệch = (S4 + 2·S5) − (S2 + 2·S1), như lf2. Vạch rộng (4 mắt trở lên) thì đi thẳng (vạch ngang, chữ T).
# - Mất vạch: dừng, quay tại chỗ tìm lại (về phía vạch trôi ra trước, tới NEAR độ, rồi phía kia FAR độ).
#   Không thấy, hay vừa qua vạch rộng trên đoạn thẳng rồi hết vạch (chữ T): cuối đường, trục đi tới điểm cuối,
#   quay đầu 180 độ.
# Mắt ở xa trục (15 cm) thì trục cắt vào trong cua: dùng tốt khi mắt gần trục (5 đến 10 cm).
SP = 20        # tốc độ
K = 4          # hệ số P (lf2: 8; mô phỏng mắt 15 cm: 4 tốt hơn)
KD = 0         # hệ số D (theo lần đọc)
EYE = 16.1     # cm, hàng mắt cách trục bánh (CAD giá cảm biến, Thắng chốt 22/12)
TURN = 20      # tốc độ quay tại chỗ khi tìm vạch
NEAR = 55      # độ, tìm về phía vạch trôi ra
FAR = 20       # độ, tìm về phía kia
STRAIGHT_CM = 6  # vạch rộng gặp sau chừng này cm vạch nằm gần giữa (|lệch| <= 1) mới tính là chữ T
T_CM = 4       # cm: vạch rộng rồi hết vạch trong chừng này là chữ T
WIDE = 8       # cm: vạch rộng dài hơn chừng này là ra khỏi đường: dừng
PIVOT = 3.4    # cm, tâm quay tại chỗ nằm trước trục: quay 180 độ thì trục tiến thêm 2 PIVOT
LEGS = 2       # 1 lượt = tới cuối đường; 2 = "1 vòng"
MAX_CM = 600   # an toàn
MAX_FINDS = 40  # an toàn: số lần tìm lại vạch tối đa


T0 = [0]


def log(*a):
    # một dòng log có giờ (ms từ lúc bắt đầu follow)
    print('T%d' % time.ticks_diff(time.ticks_ms(), T0[0]), *a)


def eyes():
    return robot._line5().values()


def err(v):
    return (v[3] + 2 * v[4]) - (v[1] + 2 * v[0])


async def find(side):
    log('FIND side', side, 'at %.1f cm' % robot.distance())
    ok = await find1(side)
    log('FIND', 'ok' if ok else 'none')
    return ok


async def find1(side):
    # quay tại chỗ tìm vạch: về phía side (1 trái, -1 phải, 0 không biết) tới NEAR độ, rồi phía kia FAR độ.
    # Thấy mắt giữa trên vạch thì dừng, trả True; không thấy thì quay về hướng cũ, trả False.
    a0 = robot.angle()
    first = side if side else 1
    for s, deg in ((first, NEAR if side else FAR), (-first, FAR)):
        # góc đích tính từ hướng ban đầu (trái dương)
        target = s * deg
        left = target > -(robot.angle() - a0)
        if left:
            await robot.set_wheels(-TURN, TURN)
        else:
            await robot.set_wheels(TURN, -TURN)
        t0 = time.ticks_ms()
        while True:
            turned = -(robot.angle() - a0)
            if (turned >= target) if left else (turned <= target):
                break
            if time.ticks_diff(time.ticks_ms(), t0) > 4000:
                break
            v = eyes()
            if v[2] and sum(v) <= 3:
                await robot.stop()
                return True
            await asleep_ms(3)
        await robot.stop()
    turned = -(robot.angle() - a0)
    if abs(turned) >= 2:
        await robot.turn_angle('right' if turned > 0 else 'left', abs(turned), TURN)
    return False


async def follow():
    robot.reset_distance_angle()
    legs = 0
    finds = 0
    cu = 0
    e0 = 0
    wide_at = None
    wide_end = None
    wide_ok = False
    lost_at = None
    lost_n = 0
    bent_at = 0.0
    T0[0] = time.ticks_ms()
    log('FOLLOW EYE', EYE, 'SP', SP, 'K', K)
    loops = 0
    t_loop = time.ticks_ms()
    if sum(eyes()) == 0 and not await find(0):
        print('LF dừng: không thấy vạch lúc xuất phát')
        return
    while legs < LEGS:
        dist = robot.distance()
        loops += 1
        if loops == 100:
            log('LOOP %d ms, %.1f cm' % (time.ticks_diff(time.ticks_ms(), t_loop) // 100, dist))
            loops = 0
            t_loop = time.ticks_ms()
        if dist > MAX_CM or finds > MAX_FINDS:
            print('LF dừng: quá quãng đường hay quá nhiều lần tìm vạch'); break
        v = eyes(); n = sum(v)
        if n >= 4:
            if wide_at is None:
                wide_at = dist
                wide_ok = dist - bent_at > STRAIGHT_CM
                log('WIDE at %.1f cm, straight %d' % (dist, wide_ok))
            if dist - wide_at > WIDE:
                await robot.stop()
                print('LF dừng: vạch rộng quá %d cm ở %.1f cm' % (WIDE, dist)); break
            lost_at = None
            lost_n = 0
            await robot.move('forward', SP)
            await asleep_ms(3)
            continue
        if wide_at is not None:
            wide_end = dist
            wide_at = None
        if n > 0:
            lost_at = None
            lost_n = 0
            e = err(v)
            if abs(e) > 1:
                bent_at = dist
            u = K * e + KD * (e - e0)
            e0 = e
            cu = e if e != 0 else cu
            await robot.set_wheels(SP + u, SP - u)
            await asleep_ms(3)
            continue
        lost_n += 1
        if lost_at is None:
            lost_at = dist
        t_end = wide_end is not None and wide_ok and dist - wide_end < T_CM
        if lost_n < (3 if t_end else 2):
            await asleep_ms(3)
            continue
        await robot.stop()
        end = None
        if t_end:
            end = wide_end                # vừa qua vạch rộng trên đoạn thẳng rồi hết vạch: chữ T
        else:
            finds += 1
            if await find(-1 if cu > 0 else (1 if cu < 0 else 0)):
                lost_at = None
                lost_n = 0
                wide_end = None
                loops = 0
                t_loop = time.ticks_ms()
                continue
            end = lost_at                 # không tìm lại được: cuối đường
        legs += 1
        print('LF cuối đường, lượt %d, %.1f cm' % (legs, robot.distance()))
        log('END', legs, 'T' if t_end else 'free end')
        cm = end + EYE - robot.distance() - (2 * PIVOT if legs < LEGS else 0)
        if cm > 0.5:
            await robot.move_distance('forward', cm, SP)
        if legs >= LEGS:
            break
        log('TURN180')
        await robot.turn_angle('right', 180, TURN + 10)
        if sum(eyes()) == 0 and not await find(0):
            print('LF dừng: quay đầu xong không thấy vạch'); break
        wide_end = None; lost_at = None; lost_n = 0; cu = 0; bent_at = robot.distance()
    await robot.stop()
    log('DONE')
    print('LF kết thúc: lượt %d, tìm lại vạch %d lần, %.1f cm' % (legs, finds, robot.distance()))


async def setup():
    print('App started')
    await robot.setup(E1, E2)
    create_task(follow())


async def main():
    await setup()
    while True:
        await asleep_ms(100)

run_loop(main())
