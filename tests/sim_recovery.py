"""Set up and recovery on the simulation: power glitches, a loose cable, a flat battery (robot 24/12/2026).

Run: nice -n 10 python3 tests/sim_recovery.py [test_name ...]

Uses the models of tests/sim_motion.py: the motor driver can stop answering (PLANT.md_off_until), the MPU6050 keeps
its configuration registers (imu_power_cut() puts it back to sleep) and battery() can read any voltage.
"""
import asyncio
import contextlib
import os
import sys
import time

sys.path.insert(0, os.path.dirname(os.path.abspath(__file__)))
import sim_motion as S  # noqa: E402

vbot = S.vbot
NO_DRIVER = 'không thấy mạch động cơ'
FOREVER = 10 ** 12


def ms():
    return S.sim_us() // 1000


def md_off(for_ms=None):
    S.PLANT.md_off_until = FOREVER if for_ms is None else S.sim_us() + for_ms * 1000


async def setup_fails(r):
    # setup() without a motor driver: ends in about a second with the Vietnamese message
    t = ms()
    try:
        await asyncio.wait_for(r.setup(), 10)
    except RuntimeError as e:
        assert NO_DRIVER in str(e), str(e)
    except Exception as e:
        raise AssertionError('raw error to the program: %r' % e)
    else:
        raise AssertionError('setup() ended without the motor driver')
    el = ms() - t
    assert 900 <= el <= 2000, el
    assert not r._ready and not r._setting_up
    return el


async def check_turn(r):
    h0 = S.PLANT.heading
    ok = await r.turn_angle('right', 90, 50)
    assert ok and r._gyro_ok and abs(S.PLANT.heading - h0 - 90) < 2.0, (ok, r._gyro_ok, S.PLANT.heading - h0)


# ---------------------------------------------------------------- MPU6050

async def t_imu_asleep_before_second_setup(out):
    # program run again without a reset, the MPU6050 lost power in between
    r = S.new_robot()
    await r.setup()
    S.PLANT.imu_power_cut()
    await r.setup()
    assert S.PLANT.mpu == {0x6B: 0x00, 0x1A: 0x03, 0x1B: 0x10}, S.PLANT.mpu
    assert r._gyro_ok and abs(r._bias - S.PLANT.bias) < 1.0, (r._gyro_ok, r._bias, out.text())
    await check_turn(r)


async def t_imu_resets_during_setup(out):
    # the chip resets right after it was configured: constant readings, so configure again and calibrate again
    r = S.new_robot()
    asyncio.get_event_loop().call_later(0.001, S.PLANT.imu_power_cut)
    await r.setup()
    assert r._gyro_ok and abs(r._bias - S.PLANT.bias) < 1.0, (r._gyro_ok, r._bias, out.text())
    await check_turn(r)


async def t_imu_answers_late(out):
    r = S.new_robot()
    S.PLANT.imu_off_until = S.sim_us() + 150_000
    await r.setup()
    assert r._gyro_ok, out.text()


async def t_imu_stuck_for_good(out):
    r = S.new_robot()
    S.PLANT.imu_stuck = True
    await asyncio.wait_for(r.setup(), 10)
    assert r._ready and not r._gyro_ok and 'cảm biến góc không đọc được' in out.text(), out.text()
    assert await r.turn_angle('right', 90, 50)


# ---------------------------------------------------------------- motor driver

async def t_driver_answers_late(out):
    r = S.new_robot()
    md_off(400)
    await r.setup()            # first setup: the driver object does not exist yet
    assert r._ready and NO_DRIVER not in out.text(), out.text()
    md_off(400)
    await r.setup()            # again with the old object
    assert r._ready and NO_DRIVER not in out.text(), out.text()
    await check_turn(r)


async def t_driver_missing(out):
    r = S.new_robot()
    md_off()
    el = await setup_fails(r)
    assert 'công tắc nguồn, pin và dây cắm' in out.text(), out.text()
    md_off(0)
    await r.setup()
    await check_turn(r)
    return 'báo sau %d ms' % el


async def t_driver_lost_before_second_setup(out):
    # driver and sensor lose power after a good run: one clear message, no errors from the background task
    r = S.new_robot()
    await r.setup()
    md_off()
    S.PLANT.imu_off_until = FOREVER
    await setup_fails(r)
    await asyncio.sleep_ms(1500)
    assert 'lỗi đọc cảm biến' not in out.text() and 'hỏng' not in out.text(), out.text()
    md_off(0)
    S.PLANT.imu_off_until = 0
    await r.setup()
    await check_turn(r)


async def t_command_and_gripper_without_setup(out):
    for cmd in ('move', 'gripper'):
        r = S.new_robot()
        md_off()
        try:
            if cmd == 'move':
                await r.move_distance('forward', 10, 50)
            else:
                await r.gripper('open')
        except RuntimeError as e:
            assert NO_DRIVER in str(e), (cmd, str(e))
        else:
            raise AssertionError(cmd + ' ran without the motor driver')
        md_off(300)
        if cmd == 'move':
            assert await r.move_distance('forward', 10, 50)
        else:
            assert await r.gripper('open')


async def t_two_tasks_and_setup_fails(out):
    # a command from another task while setup() is failing gets the same message, not an AttributeError
    r = S.new_robot()
    md_off()
    first = asyncio.ensure_future(r.setup())
    await asyncio.sleep_ms(100)
    second = asyncio.ensure_future(r.move_distance('forward', 10, 50))
    res = await asyncio.wait_for(asyncio.gather(first, second, return_exceptions=True), 10)
    for e in res:
        assert isinstance(e, RuntimeError) and NO_DRIVER in str(e), res


async def t_setup_after_stop_during_setup(out):
    # Stop in the app while setup() runs: MicroPython leaves the task where it is, its "finally" never runs
    r = S.new_robot()
    half = r.setup()
    half.send(None)            # runs up to the first wait and stays there
    r.stop_now()               # what run_loop() of vbot does at Ctrl-C
    await asyncio.wait_for(r.setup(), 10)
    assert r._ready
    half.close()


async def t_old_program_wakes_up_after_stop(out):
    # Stop during setup(), then run again without a reset: asyncio still holds the old program. It must end inside its
    # setup(), not finish it next to the new one and drive the wheels (seen on MicroPython 1.22.2, unix port).
    for after in (20, 500):    # waiting for the motor driver, calibrating
        r = S.new_robot()
        if after == 20:
            md_off(200)
        drove = []

        async def old_program():
            await r.setup()
            drove.append(ms())
            await r.set_wheels(20, 20)

        old = asyncio.ensure_future(old_program())
        await asyncio.sleep_ms(after)
        r.stop_now()
        new = asyncio.ensure_future(r.setup())
        while not new.done():
            assert not r._ready, 'ready while the new setup() still runs'
            await asyncio.sleep_ms(5)
        await asyncio.sleep_ms(1500)
        assert new.exception() is None and r._ready and r._gyro_ok and not r._setting_up, out.text()
        assert old.cancelled() and not drove, (after, old, drove)
        assert r._md is not None and S.PLANT.u[0] == 0 and S.PLANT.u[1] == 0, S.PLANT.u


async def t_stop_after_failed_setup(out):
    # the driver bus is gone during a second setup() while the wheels turn; it comes back: stop() must still stop them
    r = S.new_robot()
    await r.setup()
    await r.set_wheels(30, 30)
    await asyncio.sleep_ms(500)
    md_off()
    await setup_fails(r)
    md_off(0)
    assert S.PLANT.u[0] != 0       # the driver kept its last command
    await r.stop()
    assert S.PLANT.u[0] == 0 and S.PLANT.u[1] == 0, S.PLANT.u


async def t_gripper_port_kept_by_setup_reset_by_stop(out):
    # setup(), also one that waits for the driver, keeps the port of setup_gripper(); the end of run_loop() (app Stop
    # inside setup()) puts it back to M3 and does not block the next setup()
    r = S.new_robot()
    saved, vbot.robot = vbot.robot, r
    try:
        r.setup_gripper(vbot.M1)
        md_off(300)
        await r.setup()
        assert r._ready and r.grip_port == vbot.M1, r.grip_port
        old = asyncio.ensure_future(r.setup())
        await asyncio.sleep_ms(300)
        vbot._halt_motors()
        assert r.grip_port == vbot.M3 and not r._setting_up, (r.grip_port, r._setting_up)
        r.setup_gripper(vbot.M2)
        await asyncio.wait_for(r.setup(), 10)
        assert r._ready and r.grip_port == vbot.M2 and old.cancelled(), (r.grip_port, old)
    finally:
        vbot.robot = saved


async def t_driver_lost_in_encoder_turn(out):
    r = S.new_robot()
    await r.setup()
    r._gyro_ok = False         # turning on the encoders
    task = asyncio.ensure_future(r.turn_angle('right', 180, 30))
    await asyncio.sleep_ms(300)
    md_off()
    await asyncio.sleep_ms(1000)
    done = task.done()
    if not done:
        task.cancel()
    assert done, 'the turn still runs 1 s after the driver is gone'
    assert task.result() is False and r.last_result == 'i2c' and 'mất kết nối' in out.text(), (r.last_result, out.text())


# ---------------------------------------------------------------- battery

async def t_battery_warning(out):
    res = []
    for volts, want in ((0.0, 'công tắc nguồn'), (6.2, 'pin yếu'), (6.8, None), (7.8, None)):
        r = S.new_robot()
        S.PLANT.volts = volts
        mark = len(out.text())
        await r.setup()
        said = out.text()[mark:]
        assert r._ready, volts
        if want is None:
            assert ' V' not in said, (volts, said)
        else:
            assert want in said and '%.1f V' % volts in said and said.count('\n') == 1, (volts, said)
            res.append(said.strip())
    return ' | '.join(res)


async def t_battery_unreadable(out):
    r = S.new_robot()
    orig = S.FakeDriver.battery

    def broken(self):
        raise OSError(5)

    S.FakeDriver.battery = broken
    try:
        await r.setup()
    finally:
        S.FakeDriver.battery = orig
    assert r._ready and ' V' not in out.text(), out.text()


TESTS = [t_imu_asleep_before_second_setup, t_imu_resets_during_setup, t_imu_answers_late, t_imu_stuck_for_good,
         t_driver_answers_late, t_driver_missing, t_driver_lost_before_second_setup,
         t_command_and_gripper_without_setup, t_two_tasks_and_setup_fails, t_setup_after_stop_during_setup,
         t_old_program_wakes_up_after_stop, t_stop_after_failed_setup,
         t_gripper_port_kept_by_setup_reset_by_stop, t_driver_lost_in_encoder_turn, t_battery_warning, t_battery_unreadable]


async def run_all(names):
    failed = 0
    for t in TESTS:
        if names and t.__name__ not in names:
            continue
        out = S.Out()
        t0 = time.monotonic()
        try:
            with contextlib.redirect_stdout(out):
                note = await asyncio.wait_for(t(out), 120)
            print('PASS %-34s %5.1f s  %s' % (t.__name__, time.monotonic() - t0, note or ''))
        except Exception as e:
            failed += 1
            print('FAIL %-34s %r' % (t.__name__, e))
            print('     log:', out.text().strip().replace('\n', ' | ')[:400])
        for task in asyncio.all_tasks():
            if task is not asyncio.current_task():
                task.cancel()
        await asyncio.sleep(0.01)
    print('%d failed' % failed)
    return failed


if __name__ == '__main__':
    loop = S.VirtualLoop()
    asyncio.set_event_loop(loop)
    sys.exit(1 if loop.run_until_complete(run_all(sys.argv[1:])) else 0)
