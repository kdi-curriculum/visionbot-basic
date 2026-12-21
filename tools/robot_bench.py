# Robot side of the bench (MicroPython). Loaded into RAM by tools/run_tests.py together with vbot.py,
# vbot_mdv2.py and vbot_imu.py (one bundle, nothing written to flash, main.py untouched).
# Receives BLE text messages (OhStem 0x15 packets, ble.ble._received_msg) and answers one line
# "KQ key=value ..." per command. Commands:
#   setup [E1 E2] | fwd <cm> <speed> | back <cm> <speed> | turn <left|right> <deg> <speed>
#   time <forward|backward|left|right> <s> <speed> | fault <frozen|jumpy|weak|none> | stop | bat
#   read | reset | set <param> <value> | params | ping
# Motion commands run as tasks so "stop" works while they run.
import time
import asyncio
import ble

try:
    robot
except NameError:
    from vbot import *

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
    log = robot.log
    robot.log = None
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
        robot.p[a[0]] = float(a[1])
        _send('KQ %s=%s' % (a[0], robot.p[a[0]]))
    elif c == 'params':
        _send('KQ ' + ' '.join('%s=%s' % (k, robot.p[k]) for k in ('turn_ratio', 'lead', 'dead_left', 'dead_right',
                                                                  'kp', 'kv', 'nudge_duty')))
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
