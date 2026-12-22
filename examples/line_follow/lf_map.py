from vbot import *
from yolo_uno import *
import math
import time

# Dò line "nhớ đường" (họ D, docs/research/line-follow.md): trục bánh bám theo các điểm vạch hàng mắt đã thấy.
# - Hàng mắt nằm EYE cm trước trục. Mỗi lần mắt thấy vạch rõ (vạch ở giữa hàng mắt), chương trình ghi điểm vạch
#   theo toạ độ tính từ encoder và cảm biến góc. Trục bánh đi theo dãy điểm đó (bám điểm cách trục LOOK cm),
#   nên trục đi qua đúng chỗ mắt đã thấy vạch.
# - Trong cua, trục trên vạch thì mắt ở ngoài vạch: khi đường đã nhớ phía trước trục ngắn hơn MARGIN (hay vạch
#   vừa trôi ra mép hàng mắt rồi mất), robot dừng, quay tại chỗ từ hướng đang đi về phía cua, lấy lần cắt vạch đầu
#   tiên (gần thẳng nhất), nối điểm đó vào đường đã nhớ bằng một cung tròn, quay về hướng đường rồi đi tiếp.
# - Quét không thấy vạch (lùi BACK cm quét lại vẫn không thấy) là cuối đường: trục đi tới điểm cuối, quay đầu
#   180 độ, chạy về (LEGS lượt).
SP = 15          # tốc độ khi bám đường
TURN = 20        # tốc độ quay tại chỗ khi quét
EYE = 16.1       # cm, hàng mắt dò line trước trục bánh (CAD giá cảm biến, Thắng chốt 22/12)
PITCH = 0.87     # cm giữa hai mắt
LOOK = 6.0       # cm, điểm bám trên đường đã nhớ cách trục chừng này
MARGIN = 3.0     # cm, đường đã nhớ phía trước trục ngắn hơn chừng này thì dừng quét
NEAR = 55        # độ, quét về phía cua tới chừng này
FAR = 20         # độ, quét về phía ngược lại; không biết phía cua thì quét mỗi bên chừng này trước, rồi NEAR
LOST_CM = 4      # cm, vạch trôi ra mép hàng mắt rồi mất quá chừng này cm thì dừng quét ngay (vào cua)
GATE = 1.0       # cm, điểm mắt thấy lệch khỏi hướng cuối đường đã nhớ quá GATE + 0,09 d + d^2 / 20 thì bỏ
                 # (d: khoảng tiến so với điểm cuối, nhận d từ 0,7 tới 20 cm)
SWEPT = 1.7      # cm, khi quét vạch phải trôi qua hàng mắt ít nhất chừng này mới tính là cắt qua vạch
BACK = 5         # cm, quét không thấy thì lùi chừng này quét lại một lần
PIVOT = 3.4      # cm, tâm quay tại chỗ nằm trước trục (đo 29/11), dùng để tính vị trí trục khi quay
OFF_MAP = 8      # cm, trục cách điểm gần nhất của đường nhớ quá chừng này thì dừng (an toàn)
WIDE = 15        # cm, mắt thấy vùng tối rộng (4 mắt trở lên) dài hơn chừng này là ra khỏi thảm: dừng
REUSE = 1        # 1: lượt về đi lại theo đường đã nhớ ở lượt đi (không quét; mắt chỉ để chỉnh vị trí)
LEGS = 2         # 1 lượt = tới cuối đường; 2 = "1 vòng" (tới cuối, quay đầu, về)
MAX_CM = 700     # an toàn: quãng đường tối đa
MAX_SCANS = 60   # an toàn: số lần quét tối đa
TRACK = 11.66    # cm, khoảng cách hai bánh

P = [0.0, 0.0, 0.0, 0.0]    # x, y (cm), hướng (rad, ngược kim đồng hồ), quãng đường encoder lần đọc trước
MX = []
MY = []
MK = []                      # 1: điểm mắt thấy thật, 0: điểm nội suy (cung nối tới điểm quét)
MI = [0]                     # chỉ số điểm đã nhớ gần trục nhất
ST = {'scans': 0, 'reject': 0, 'side': 0, 'arc': 0, 'arc_at': 0, 't0': 0}


def log(*a):
    # một dòng log có giờ (ms từ lúc bắt đầu follow)
    print('T%d' % time.ticks_diff(time.ticks_ms(), ST['t0']), *a)


def odo(pivot=False):
    d = robot.distance()
    h = -math.radians(robot.angle())
    ds = d - P[3]
    h0 = P[2]
    hm = (h + h0) / 2
    P[0] += ds * math.cos(hm)
    P[1] += ds * math.sin(hm)
    if pivot:
        # quay tại chỗ: trục quay quanh điểm PIVOT cm phía trước
        P[0] += PIVOT * (math.cos(h0) - math.cos(h))
        P[1] += PIVOT * (math.sin(h0) - math.sin(h))
    P[2] = h
    P[3] = d


def eyes():
    return robot._line5().values()


def kind(v):
    # 0: không thấy, 1: vạch (1..3 mắt liền nhau), 2: vạch rộng / lạ; và vị trí vạch (cm, phải dương).
    # Một mắt tối lẻ loi cạnh một nhóm 2..3 mắt là đọc sai: bỏ mắt lẻ đó.
    groups = []
    for i in range(5):
        if v[i]:
            if groups and groups[-1][-1] == i - 1:
                groups[-1].append(i)
            else:
                groups.append([i])
    if not groups:
        return 0, 0.0
    if len(groups) > 1:
        groups.sort(key=len)
        if len(groups) == 2 and len(groups[0]) == 1 and len(groups[1]) >= 2:
            groups = [groups[1]]
        else:
            return 2, 0.0
    g = groups[0]
    if len(g) > 3:
        return 2, 0.0
    return 1, (sum(g) / len(g) - 2) * PITCH


def look():
    return kind(eyes())


def eye_point(pos):
    c = math.cos(P[2])
    s = math.sin(P[2])
    return P[0] + EYE * c + pos * s, P[1] + EYE * s - pos * c


def add_point(x, y, seen=1):
    MX.append(x)
    MY.append(y)
    MK.append(seen)


def drop_guess():
    # bỏ các điểm nội suy phía trước trục: lần quét mới là số đo thật, thay cho phần đoán
    while len(MX) > MI[0] + 2 and MK[-1] == 0:
        MX.pop()
        MY.pop()
        MK.pop()


def end_dir():
    # hướng ở cuối đường đã nhớ (vector đơn vị), từ điểm cuối và điểm cách đó khoảng 2 cm
    j = len(MX) - 2
    while j > 0 and (MX[-1] - MX[j]) ** 2 + (MY[-1] - MY[j]) ** 2 < 4:
        j -= 1
    if j < 0:
        return math.cos(P[2]), math.sin(P[2])
    dx = MX[-1] - MX[j]
    dy = MY[-1] - MY[j]
    d = math.sqrt(dx * dx + dy * dy)
    if d < 0.3:
        return math.cos(P[2]), math.sin(P[2])
    return dx / d, dy / d


def end_curv():
    # độ cong cuối đường đã nhớ (1/cm, trái dương), từ 3 điểm cách nhau khoảng 6 cm
    n = len(MX)
    pts = [n - 1]
    j = n - 1
    while j > 0 and len(pts) < 3:
        j -= 1
        k = pts[-1]
        if (MX[k] - MX[j]) ** 2 + (MY[k] - MY[j]) ** 2 >= 36:
            pts.append(j)
    if len(pts) < 3:
        return 0.0
    a, b, c = pts[2], pts[1], pts[0]
    abx, aby = MX[b] - MX[a], MY[b] - MY[a]
    bcx, bcy = MX[c] - MX[b], MY[c] - MY[b]
    acx, acy = MX[c] - MX[a], MY[c] - MY[a]
    la = math.sqrt((abx * abx + aby * aby) * (bcx * bcx + bcy * bcy) * (acx * acx + acy * acy))
    return 2 * (abx * bcy - aby * bcx) / la if la > 0 else 0.0


def arc_k(x, y):
    # độ cong (1/cm, trái dương) của cung tròn đi từ điểm cuối đường đã nhớ (giữ hướng cuối) tới (x, y),
    # và khoảng tiến của (x, y) dọc hướng cuối
    tx, ty = end_dir()
    dx = x - MX[-1]
    dy = y - MY[-1]
    d2 = dx * dx + dy * dy
    return (2 * (tx * dy - ty * dx) / d2 if d2 > 1 else 0.0), dx * tx + dy * ty


def observe(px, py):
    # thêm điểm mắt thấy vào cuối đường đã nhớ nếu nó nối tiếp được
    if not MX:
        add_point(px, py)
        return
    tx, ty = end_dir()
    dx = px - MX[-1]
    dy = py - MY[-1]
    along = dx * tx + dy * ty
    lat = tx * dy - ty * dx
    if along < 0.7 or along > 20:
        return
    if abs(lat) > GATE + 0.09 * along + along * along / 20:
        ST['reject'] += 1
        return
    add_point(px, py)
    if ST['arc'] and len(MX) - ST['arc_at'] > 8:
        ST['arc'] = 0            # mắt lại thấy vạch đủ dài: hết cung quét


def extend_arc(px, py):
    # cung tròn từ điểm cuối (giữ hướng cuối) tới điểm quét được, mỗi 1 cm một điểm
    ex, ey = MX[-1], MY[-1]
    tx, ty = end_dir()
    k, along = arc_k(px, py)
    dx, dy = px - ex, py - ey
    chord = math.sqrt(dx * dx + dy * dy)
    if chord < 1:
        return
    ST['arc'] = (1 if k > 0 else -1) if abs(k) > 0.02 else 0
    if abs(k) < 1e-4:
        ln = chord
    else:
        ln = 2 * math.asin(min(1.0, abs(k) * chord / 2)) / abs(k)
    n = int(ln) + 1
    for i in range(1, n + 1):
        s = ln * i / n
        if abs(k) < 1e-4:
            add_point(ex + tx * s, ey + ty * s, 0 if i < n else 1)
        else:
            a = k * s
            add_point(ex + (math.sin(a) * tx - (1 - math.cos(a)) * ty) / k,
                      ey + (math.sin(a) * ty + (1 - math.cos(a)) * tx) / k, 0 if i < n else 1)
    ST['arc_at'] = len(MX)


def rel_angle(px, py):
    # góc (độ, trái dương) của điểm so với hướng robot
    a = math.degrees(math.atan2(py - P[1], px - P[0]) - P[2])
    while a > 180:
        a -= 360
    while a < -180:
        a += 360
    return a


def face(x, y):
    # góc (độ, trái dương) cần quay tại chỗ để mũi hướng vào điểm (x, y). Quay tại chỗ thì trục dời theo tâm quay
    # (PIVOT cm phía trước), nên tính hướng từ chỗ trục sẽ đứng sau khi quay, không phải chỗ trục đang đứng.
    h0 = P[2]
    h = math.atan2(y - P[1], x - P[0])
    for _ in range(4):
        ax = P[0] + PIVOT * (math.cos(h0) - math.cos(h))
        ay = P[1] + PIVOT * (math.sin(h0) - math.sin(h))
        h = math.atan2(y - ay, x - ax)
    a = math.degrees(h - h0)
    while a > 180:
        a -= 360
    while a < -180:
        a += 360
    return a


async def turn_to(deg):
    # quay tại chỗ deg độ (trái dương), chính xác theo cảm biến góc
    while deg > 180:
        deg -= 360
    while deg < -180:
        deg += 360
    if abs(deg) >= 2:
        await robot.turn_angle('left' if deg > 0 else 'right', abs(deg), TURN)
    odo(True)


async def sweep(to_deg, ok):
    # quay tại chỗ tới góc to_deg (độ, trái dương, tính từ hướng lúc bắt đầu quét, ST['h0']), trả về lần cắt
    # vạch hẹp đầu tiên mà ok(x, y) đúng: (x, y), hoặc None. Một lần cắt vạch: trắng, vạch trôi qua hàng mắt
    # (vị trí vạch đổi ít nhất SWEPT cm, không quá một lần đọc thấy vùng tối rộng), trắng.
    left = to_deg > math.degrees(P[2] - ST['h0'])
    if look()[0] != 0:
        # hàng mắt đang chạm vạch: quay ngược lại cho qua hết vạch rồi mới quét
        if left:
            await robot.set_wheels(TURN, -TURN)
        else:
            await robot.set_wheels(-TURN, TURN)
        w = 0
        a0 = robot.angle()
        while w < 2 and abs(robot.angle() - a0) < 25:
            odo(True)
            w = w + 1 if look()[0] == 0 else 0
            await asleep_ms(3)
    if left:
        await robot.set_wheels(-TURN, TURN)
    else:
        await robot.set_wheels(TURN, -TURN)
    run = []
    ps = []
    bad = 0
    gap = 2
    got = None
    t0 = time.ticks_ms()
    while True:
        odo(True)
        a = math.degrees(P[2] - ST['h0'])
        over = (a - to_deg) if left else (to_deg - a)
        if over >= 0 and (not run or over > 15):
            break
        if time.ticks_diff(time.ticks_ms(), t0) > 4000:
            break
        k, pos = look()
        if k == 1:
            if gap >= 2 or run:
                run.append(eye_point(pos))
                ps.append(pos)
            gap = 0
        elif k == 2:
            bad += 1
            gap = 0
        else:
            gap += 1
            if gap == 2:
                if run and bad < 2 and max(ps) - min(ps) >= SWEPT:
                    n = len(run)
                    x = sum(p[0] for p in run) / n
                    y = sum(p[1] for p in run) / n
                    if ok(x, y):
                        got = (x, y)
                        break
                run = []
                ps = []
                bad = 0
        await asleep_ms(3)
    await robot.stop()
    odo(True)
    return got


def scan_side():
    # phía cua (1 trái, -1 phải, 0 không biết): cung quét lần trước cong về đâu, hay vạch vừa trôi ra mép nào,
    # hay độ cong cuối đường đã nhớ
    if ST['arc']:
        return ST['arc']
    if ST['side']:
        return ST['side']
    k = end_curv()
    if abs(k) > 0.03:
        return 1 if k > 0 else -1
    return 0


async def scan1():
    # tìm điểm vạch kế tiếp; trả (x, y) hoặc None. Robot quay về hướng ban đầu nếu không thấy.
    ST['scans'] += 1
    ST['h0'] = P[2]
    side = scan_side()
    log('SCAN', ST['scans'], 'at %.1f %.1f h %.0f side %d' % (P[0], P[1], math.degrees(P[2]), side))

    def ok_side(x, y):
        return True

    best = None
    for to in ((side * NEAR, -side * FAR) if side else (FAR, -FAR, NEAR, -NEAR)):
        best = await sweep(to, ok_side)
        if best is not None:
            break
    log('SCAN', ST['scans'], 'end ->', 'none' if best is None else '%.0f deg, %.1f %.1f' % (
        rel_angle(best[0], best[1]) + math.degrees(P[2] - ST['h0']), best[0], best[1]))
    if best is None:
        await turn_to(math.degrees(ST['h0'] - P[2]))
    return best


async def scan():
    # quét; không thấy thì lùi BACK cm quét lại một lần (vạch kế tiếp có thể trùng chỗ giao với vạch ngang,
    # hay một lần đọc sai làm hỏng lần cắt vạch)
    ST['a0'] = (P[0], P[1])     # chỗ trục trước khi quét (quay tại chỗ làm trục dời, quay về thì về lại)
    p = await scan1()
    if p is None and BACK > 0:
        log('BACK', BACK)
        await robot.move_distance('backward', BACK, SP)
        odo()
        ST['a0'] = (P[0], P[1])
        p = await scan1()
    ST['side'] = 0
    return p


def ahead():
    # cập nhật điểm gần trục nhất; trả (chỉ số điểm bám, khoảng còn lại tới cuối đường đã nhớ)
    n = len(MX)
    i = MI[0]
    while i + 1 < n:
        a = (MX[i] - P[0]) ** 2 + (MY[i] - P[1]) ** 2
        b = (MX[i + 1] - P[0]) ** 2 + (MY[i + 1] - P[1]) ** 2
        if b > a and a > 0.25:
            break
        i += 1
    MI[0] = i
    j = i
    while j < n - 1 and (MX[j] - P[0]) ** 2 + (MY[j] - P[1]) ** 2 < LOOK * LOOK:
        j += 1
    # còn lại: từ trục tới điểm gần nhất, rồi dọc đường đã nhớ tới điểm cuối
    rem = 0.0
    k = i
    while k + 1 < n and rem < 2 * MARGIN:
        rem += math.sqrt((MX[k + 1] - MX[k]) ** 2 + (MY[k + 1] - MY[k]) ** 2)
        k += 1
    if i + 1 >= n:
        rem = 0.0
    return j, rem


def off_map():
    # bình phương khoảng cách từ trục tới điểm gần nhất của đường nhớ quanh chỗ đang bám
    i = MI[0]
    best = 1e9
    for k in range(max(0, i - 10), min(len(MX), i + 40)):
        d = (MX[k] - P[0]) ** 2 + (MY[k] - P[1]) ** 2
        if d < best:
            best = d
    return best


async def seed():
    # bắt đầu một lượt (trục đang trên vạch): tìm vạch trước mặt, nhớ đoạn thẳng từ trục tới đó
    del MX[:]
    del MY[:]
    del MK[:]
    MI[0] = 0
    ST['side'] = 0
    ST['arc'] = 0
    k, pos = look()
    if k == 1:
        px, py = eye_point(pos)
    else:
        add_point(P[0], P[1])
        add_point(P[0] + 0.5 * math.cos(P[2]), P[1] + 0.5 * math.sin(P[2]))
        ST['h0'] = P[2]
        got = await sweep(50, lambda x, y: True)
        if got is None:
            got = await sweep(-50, lambda x, y: True)
        if got is None:
            return False
        px, py = got
        del MX[:]
        del MY[:]
        del MK[:]
        await turn_to(face(px, py))
    add_point(P[0], P[1])
    for i in range(1, 16):
        add_point(P[0] + (px - P[0]) * i / 15, P[1] + (py - P[1]) * i / 15)
    return True


def reverse_map():
    # lượt về theo đường đã nhớ: đảo dãy điểm (bỏ phần trục chưa tới)
    i = MI[0]
    xs = MX[:i + 1]
    ys = MY[:i + 1]
    xs.reverse()
    ys.reverse()
    del MX[:]
    del MY[:]
    del MK[:]
    for x, y in zip(xs, ys):
        add_point(x, y)
    MI[0] = 0


def correct(px, py):
    # REUSE: mắt thấy vạch ở (px, py); điểm gần nhất trên đường đã nhớ (trong khoảng EYE + 5 cm trước trục) cho
    # biết vị trí robot đã trôi bao nhiêu: kéo vị trí về một phần
    i = MI[0]
    n = len(MX)
    best = None
    j = i
    while j < n:
        d = (MX[j] - px) ** 2 + (MY[j] - py) ** 2
        if best is None or d < best[0]:
            best = (d, j)
        if (MX[j] - P[0]) ** 2 + (MY[j] - P[1]) ** 2 > (EYE + 5) ** 2:
            break
        j += 1
    if best is None or best[0] > 9:
        return
    j = best[1]
    P[0] += 0.05 * (MX[j] - px)
    P[1] += 0.05 * (MY[j] - py)


async def follow():
    robot.reset_distance_angle()
    P[0] = P[1] = P[2] = P[3] = 0.0
    legs = 0
    wide_at = None
    lost_at = None
    edge = 0         # vạch đang chạm mắt ngoài cùng: 1 bên trái (S1), -1 bên phải (S5)
    reuse = False
    tracking = False  # mắt đang thấy vạch liền mạch từ giữa hàng
    last_pos = None
    ST['t0'] = time.ticks_ms()
    log('FOLLOW EYE', EYE, 'SP', SP)
    ok = await seed()
    log('SEED', ok, len(MX))
    if not ok:
        print('LF dừng: không thấy vạch lúc xuất phát')
        await robot.stop()
        return
    loops = 0
    t_loop = time.ticks_ms()
    while legs < LEGS:
        odo()
        if loops == 0:
            t_loop = time.ticks_ms()
        loops += 1
        if loops == 101:
            # thời gian một vòng lặp bám đường (mô phỏng giả định khoảng 20 ms)
            log('LOOP %d ms, at %.1f %.1f, map %d' % (time.ticks_diff(time.ticks_ms(), t_loop) // 100, P[0], P[1], len(MX)))
            loops = 0
        if robot.distance() > MAX_CM:
            print('LF dừng: quá quãng đường')
            break
        if ST['scans'] > MAX_SCANS:
            print('LF dừng: quét quá nhiều lần')
            break
        v = eyes()
        k, pos = kind(v)
        if k == 2:
            edge = 0
            ST['side'] = 0      # vạch ngang, chữ T: mất vạch sau đó không phải vào cua
            if not reuse:
                ST['wide'] = eye_point(0.0)   # chỗ vạch rộng cuối cùng mắt thấy (chữ T ở cuối đường)
            if wide_at is None:
                wide_at = robot.distance()
            # lượt về theo đường nhớ: mắt có thể chạy trên băng keo ngoài cua (mắt 16 cm lệch ra ngoài 7 cm),
            # nên không xét vùng tối rộng; an toàn bằng khoảng cách trục tới đường nhớ (dưới)
            if not reuse and robot.distance() - wide_at > WIDE:
                print('LF dừng: vùng tối rộng quá %d cm' % WIDE)
                break
        else:
            wide_at = None
        if k == 1:
            lost_at = None
            if v[0] or v[4]:
                # vạch ở mép hàng mắt: chỉ tính là vạch trôi ra mép khi ngay trước đó mắt đang thấy vạch liền
                # mạch từ giữa hàng (không phải mép băng keo, sàn)
                edge = (1 if v[0] else -1) if tracking else 0
            else:
                edge = 0
                tracking = True
            # hai lần đọc liền nhau thấy vạch ở gần cùng chỗ mới ghi (một lần đọc sai không thành điểm vạch);
            # vạch chạm mắt ngoài cùng không ghi (thử trên mô phỏng: mép băng keo xanh làm hỏng đường nhớ)
            if not (v[0] or v[4]) and last_pos is not None and abs(pos - last_pos) < 0.9:
                px, py = eye_point(pos)
                if reuse:
                    correct(px, py)
                else:
                    observe(px, py)
            last_pos = pos
        else:
            tracking = False
            last_pos = None
        if k == 0:
            if edge:
                ST['side'] = edge            # vạch trôi ra mép rồi mất: đường cong về phía đó
                edge = 0
            if lost_at is None:
                lost_at = robot.distance()
        j, rem = ahead()
        if off_map() > OFF_MAP * OFF_MAP:
            print('LF dừng: trục rời đường nhớ quá %d cm' % OFF_MAP)
            break
        early = not reuse and ST['side'] != 0 and lost_at is not None and robot.distance() - lost_at > LOST_CM
        if rem < MARGIN or early:
            await robot.stop()
            odo()
            log('STOP rem %.1f early %d side %d map %d' % (rem, early, ST['side'], len(MX)))
            loops = 0
            p = None if reuse else await scan()
            lost_at = None
            tracking = False
            edge = 0
            if p is None:
                legs += 1
                print('LF cuối đường, lượt %d, %.1f cm, quét %d' % (legs, robot.distance(), ST['scans']))
                log('END', legs)
                # trục tới điểm cuối (đi thẳng theo hướng hiện tại một đoạn bằng khoảng tiến tới điểm cuối).
                # Điểm cuối: cuối đường đã nhớ, hay chữ T nếu mắt vừa thấy vạch rộng ngay sau đó (mắt không ghi
                # điểm trên thanh ngang chữ T nên đường nhớ dừng trước T vài cm)
                ex, ey = MX[-1], MY[-1]
                w = ST.get('wide')
                if w is not None and not reuse:
                    tx, ty = end_dir()
                    dw = (w[0] - ex) * tx + (w[1] - ey) * ty
                    lw = abs(tx * (w[1] - ey) - ty * (w[0] - ex))
                    if 0 < dw < 10 and lw < 3:
                        ex, ey = ex + dw * tx, ey + dw * ty
                        add_point(ex, ey)
                        log('END at T +%.1f' % dw)
                along = (ex - P[0]) * math.cos(P[2]) + (ey - P[1]) * math.sin(P[2])
                if legs < LEGS:
                    along -= 2 * PIVOT  # quay 180 độ quanh điểm PIVOT phía trước: trục tiến thêm 2 PIVOT
                if along > 0.5:
                    await robot.move_distance('forward', along, SP)
                elif along < -0.5:
                    await robot.move_distance('backward', -along, SP)
                odo()
                if legs >= LEGS:
                    break
                log('TURN180')
                await robot.turn_angle('right', 180, TURN + 10)
                odo(True)
                ST['wide'] = None
                if REUSE:
                    log('REUSE map', MI[0] + 1)
                    reverse_map()
                    reuse = True
                    continue
                if not await seed():
                    print('LF dừng: quay đầu xong không thấy vạch')
                    break
                continue
            drop_guess()
            k_arc, along = arc_k(p[0], p[1])
            if along > 0.5:
                extend_arc(p[0], p[1])
            # điểm bám tính từ chỗ trục trước khi quét (sau khi quay về, trục về gần chỗ đó), rồi quay mũi vào nó
            ax, ay = ST['a0']
            n = len(MX)
            jj = MI[0]
            while jj < n - 1 and (MX[jj] - ax) ** 2 + (MY[jj] - ay) ** 2 < LOOK * LOOK:
                jj += 1
            a = face(MX[jj], MY[jj])
            log('ARC k %.3f along %.1f map %d turn %.0f' % (k_arc, along, n, a))
            await turn_to(a)
            ahead()
            continue
        tx = MX[j] - P[0]
        ty = MY[j] - P[1]
        c = math.cos(P[2])
        s = math.sin(P[2])
        xr = tx * c + ty * s
        yr = -tx * s + ty * c
        d2 = xr * xr + yr * yr
        if xr <= 0.3:
            await robot.stop()
            log('BEHIND turn')
            await turn_to(face(MX[j], MY[j]))
            continue
        q = TRACK * yr / d2      # = độ cong * TRACK / 2
        if q > 1.2:
            q = 1.2
        if q < -1.2:
            q = -1.2
        await robot.set_wheels(SP * (1 - q), SP * (1 + q))
        await asleep_ms(3)
    await robot.stop()
    log('DONE')
    print('LF kết thúc: lượt %d, quét %d, bỏ %d điểm, %.1f cm' % (legs, ST['scans'], ST['reject'], robot.distance()))


async def setup():
    print('App started')
    await robot.setup(E1, E2)
    create_task(follow())


async def main():
    await setup()
    while True:
        await asleep_ms(100)

run_loop(main())
