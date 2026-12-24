# Robot side of the bench (MicroPython). Loaded into RAM by tools/run_tests.py together with vbot.py,
# vbot_mdv2.py and vbot_imu.py (one bundle, nothing written to flash, main.py untouched).
# Receives BLE text messages (OhStem 0x15 packets, ble.ble._received_msg) and answers one line
# "KQ key=value ..." per command. Commands:
#   setup [E1 E2] | fwd <cm> <speed> | back <cm> <speed> | turn <left|right> <deg> <speed>
#   time <forward|backward|left|right> <s> <speed> | fault <frozen|jumpy|weak|none> | stop | bat
#   read | reset | set <param> <value> | params [name ...] | ping
#   trace: samples of the last fwd/back/turn/time run (robot.log every p['log_ms'] ms, at most 800 rows):
#     "KQ trace=start rows=N cols=ms,l,r,h,dl,dr", then packets "KQ tr=<k> d=<row>;<row>..." (at most 180 chars),
#     then "KQ trace=end rows=N packets=K". Row: ms, left and right wheel deg, heading deg, left and right duty %.
# Step 2 (docs/step2-sensors.md):
#   grip <open|close> | grip port <M1|M2|M3|M4> | sonar probe | sonar read [n] | line [led 0|1]
#   color learn <name> | color check
# Motion and gripper commands run as tasks so "stop" works while they run.
import time
import asyncio
import ble

try:
    robot
except NameError:
    from vbot import *
try:
    chroma
except NameError:
    from vbot_sensors import Sonar, chroma, nearest_builtin

_ble = ble.ble


def _send(s):
    try:
        _ble.send(s)
    except Exception as e:
        print('send failed', e)


def _bat():
    try:
        return robot._md.battery()
    except Exception:
        return -1


def _still_max(log, col):
    if not log:
        return -1
    worst = 0
    t_last = log[0][0]
    p_last = log[0][col]
    for row in log[1:]:
        if abs(row[col] - p_last) >= 1.0:
            t_last = row[0]
            p_last = row[col]
        worst = max(worst, row[0] - t_last)
    return worst


def _speed_dev(log, col, sign, want):
    # mean wheel speed (deg/s) after the first 300 ms, deviation in % from want
    rows = [r for r in log if r[0] >= 300]
    if len(rows) < 2 or want == 0:
        return 0.0, 0.0
    v = sign * (rows[-1][col] - rows[0][col]) * 1000 / max(1, rows[-1][0] - rows[0][0])
    return v, (v - want) * 100 / want


_last_log = []


async def _send_trace():
    rows = _last_log
    _send('KQ trace=start rows=%d cols=ms,l,r,h,dl,dr' % len(rows))
    await asyncio.sleep_ms(40)
    k = 0
    buf = ''
    for row in rows:
        item = '%d,%.1f,%.1f,%.2f,%.1f,%.1f' % row
        if buf and len(buf) + len(item) > 160:
            k += 1
            _send('KQ tr=%d d=%s' % (k, buf))
            buf = ''
            await asyncio.sleep_ms(40)
        buf = item if not buf else buf + ';' + item
    if buf:
        k += 1
        _send('KQ tr=%d d=%s' % (k, buf))
        await asyncio.sleep_ms(40)
    _send('KQ trace=end rows=%d packets=%d' % (len(rows), k))


async def _motion(kind, a):
    t0 = time.ticks_ms()
    d0 = robot.distance()
    h0 = robot.angle()
    if robot._ready:
        robot._read_wheels()
    l0 = robot.left.pos if robot.left else 0
    r0 = robot.right.pos if robot.right else 0
    robot.log = []
    try:
        if kind == 'fwd':
            ok = await robot.move_distance('forward', float(a[0]), float(a[1]))
        elif kind == 'back':
            ok = await robot.move_distance('backward', float(a[0]), float(a[1]))
        elif kind == 'turn':
            ok = await robot.turn_angle(a[0], float(a[1]), float(a[2]))
        else:
            ok = await robot.move_time(a[0], float(a[1]), float(a[2]))
    except Exception as e:
        _send('KQ result=error msg=%s' % str(e).replace(' ', '_'))
        return
    ms = time.ticks_diff(time.ticks_ms(), t0)
    await asyncio.sleep_ms(300)  # let it settle before reading
    global _last_log
    log = robot.log
    robot.log = None
    _last_log = log or []
    robot._read_wheels()
    s = 'KQ result=%s ok=%d ms=%d dist=%.2f angle=%.2f wl=%.0f wr=%.0f gyro=%d ratio=%.3f lead=%.3f bat=%.1f' % (
        robot.last_result, 1 if ok else 0, ms, robot.distance() - d0, robot.angle() - h0,
        robot.left.pos - l0, robot.right.pos - r0, 1 if robot._gyro_ok else 0,
        robot.p['turn_ratio'], robot.p['lead'], _bat())
    if kind == 'time' and a[0] in ('forward', 'backward'):
        sign = 1 if a[0] == 'forward' else -1
        want = float(a[2]) * DEG_S_PER_SPEED
        vl, dl = _speed_dev(log, 1, sign, want)
        vr, dr = _speed_dev(log, 2, sign, want)
        s += ' still_l=%d still_r=%d v_l=%.1f v_r=%.1f dev_l=%.1f dev_r=%.1f want=%.1f' % (
            _still_max(log, 1), _still_max(log, 2), vl, vr, dl, dr, want)
    _send(s)


def _j(vals, fmt='%d'):
    return '/'.join(fmt % v for v in vals)


async def _grip(action):
    robot.grip_log = []
    t0 = time.ticks_ms()
    try:
        ok = await robot.gripper(action)
    except Exception as e:
        _send('KQ result=error msg=%s' % str(e).replace(' ', '_'))
        return
    ms = time.ticks_diff(time.ticks_ms(), t0)
    log = robot.grip_log or []
    robot.grip_log = None
    vib = [v for _, v, _ in log if v >= 0]
    run = sorted(vib[:-2]) if len(vib) > 2 else []
    s = 'KQ result=%s ok=%d ms=%d grip_ms=%d state=%s windows=%d bat=%.1f' % (
        robot.last_result, 1 if ok else 0, ms, getattr(robot, 'grip_ms', ms), robot.grip_state, len(vib), _bat())
    if run:
        s += ' vib_run_min=%.4f vib_run_med=%.4f vib_run_max=%.4f' % (run[0], run[len(run) // 2], run[-1])
    if vib:
        s += ' vib_end=%s samples=%d' % (_j(vib[-2:], '%.4f'), log[-1][2])
    _send(s)


_learned = {}


def _color_reply(c):
    cc, tot = chroma(c)
    return 'rgb=%s chroma=%s sum=%d builtin=%s' % (_j(c), _j(cc, '%.3f'), tot, nearest_builtin(c))


async def _sensor(c, a):
    if c == 'sonar':
        if a and a[0] == 'probe':
            sn = Sonar()
            robot._sonar = sn
            pins = sn.probe(use_saved=False)
            _send('KQ pins=%s probe_ms=%d log=%s' % (_j(pins) if pins else 'none', sn.probe_ms,
                                                      sn.probe_log.strip().replace(' ', ',') or '-'))
            return
        n = int(a[1]) if len(a) > 1 else 5
        vals = []
        for _ in range(n):
            vals.append(robot.sonar_cm())
            await asyncio.sleep_ms(60)
        good = sorted(v for v in vals if v != 999)
        if good:
            _send('KQ cm=%.1f min=%.1f max=%.1f n=%d bad=%d pins=%s' % (
                good[len(good) // 2], good[0], good[-1], n, n - len(good), _j(robot._sonar.pins)))
        else:
            _send('KQ cm=999 n=%d bad=%d' % (n, n))
    elif c == 'line':
        ln = robot._line5()
        if len(a) > 1 and a[0] == 'led':
            ln.set_led(a[1] == '1')
            await asyncio.sleep_ms(100)
        raw = ln.raw()
        if raw is None:
            _send('KQ result=missing')
            return
        _send('KQ raw=%s dig=%s thr=%d' % (_j(raw), _j(ln.values()), ln.threshold))
    elif c == 'color':
        col = robot._color_sensor()
        c0 = robot.color()
        await asyncio.sleep_ms(250)   # 4 fresh samples
        cur = robot.color()
        if not col.ok:
            _send('KQ result=missing')
            return
        if a and a[0] == 'learn':
            _learned[a[1]] = cur
            _send('KQ name=%s %s' % (a[1], _color_reply(cur)))
        else:
            hits = [k for k, v in _learned.items() if robot.is_color(v)]
            rgb = [k for k in ('red', 'green', 'blue') if robot.is_color(k)]
            _send('KQ match=%s rgb_match=%s %s' % (','.join(hits) or 'none', ','.join(rgb) or 'none', _color_reply(cur)))


async def _handle(text):
    p = text.split()
    if not p:
        return
    c = p[0]
    a = p[1:]
    if c == 'ping':
        _send('KQ pong=1 ready=%d bat=%.1f' % (1 if robot._ready else 0, _bat()))
    elif c == 'setup':
        await robot.setup(a[0] if a else E1, a[1] if len(a) > 1 else E2)
        _send('KQ setup=1 gyro=%d bias=%.1f bat=%.1f' % (1 if robot._gyro_ok else 0, robot._bias, _bat()))
    elif c in ('fwd', 'back', 'turn', 'time'):
        asyncio.create_task(_motion(c, a))
    elif c == 'trace':
        asyncio.create_task(_send_trace())
    elif c == 'grip':
        if a[0] == 'port':
            robot.setup_gripper(a[1])
            _send('KQ port=%s' % a[1])
        else:
            asyncio.create_task(_grip(a[0]))
    elif c in ('sonar', 'line', 'color'):
        await _sensor(c, a)
    elif c == 'stop':
        await robot.stop()
        _send('KQ stopped=1')
    elif c == 'fault':
        robot.simulate_gyro_fault(None if a[0] == 'none' else a[0])
        _send('KQ fault=%s gyro=%d' % (a[0], 1 if robot._gyro_ok else 0))
    elif c == 'bat':
        _send('KQ bat=%.1f' % _bat())
    elif c == 'read':
        _send('KQ dist=%.2f angle=%.2f gyro=%d' % (robot.distance(), robot.angle(), 1 if robot._gyro_ok else 0))
    elif c == 'reset':
        robot.reset_distance_angle()
        _send('KQ reset=1')
    elif c == 'set':
        v = float(a[1])
        if a[0] == 'line_thr':
            robot._line5().threshold = int(v)
        elif a[0] in ('chroma_tol', 'bright_tol'):
            setattr(robot._color_sensor(), a[0], v)
        else:
            robot.p[a[0]] = v
        _send('KQ %s=%s' % (a[0], v))
    elif c == 'params':
        names = a or ('turn_ratio', 'lead', 'dead_left', 'dead_right', 'kp', 'kv', 'nudge_duty', 'grip_vib', 'grip_skip_ms')
        _send('KQ ' + ' '.join('%s=%s' % (k, robot.p.get(k)) for k in names))
    else:
        _send('KQ unknown=%s' % c)


async def bench_main():
    print('vbot bench ready')
    _send('KQ bench=ready')
    while True:
        m = _ble._received_msg
        if m:
            _ble._received_msg = None
            if m[0] == 'string':
                try:
                    await _handle(m[2])
                except Exception as e:
                    _send('KQ result=error msg=%s' % str(e).replace(' ', '_'))
        await asyncio.sleep_ms(20)


try:
    from yolo_uno import run_loop  # OhStem loop (keeps BLE and the BOOT button serviced)
except ImportError:
    run_loop = asyncio.run
run_loop(bench_main())
