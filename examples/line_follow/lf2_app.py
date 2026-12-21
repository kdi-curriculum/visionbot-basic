# Mã Python app OhStem sinh ra từ chương trình khối lf2 (phiên 21/12, results/handoff/vbot-run/lf2_app.py), giữ nguyên
# để so trên mô phỏng với lần chạy thật. Đi theo vạch, đếm vạch rộng, tới vạch rộng thứ 3 (chữ T) thì dừng; không quay đầu.
from vbot import *
from yolo_uno import *

s1 = None
s2 = None
s3 = None
s4 = None
s5 = None
n = None
lech = None
cu = None
mat = None
vach = None
tren_vach = None

async def task_forever():
  global s1, s2, s3, s4, s5, n, lech, cu, mat, vach, tren_vach
  while True:
    await asleep_ms(50)
    if vach >= 3:
      await robot.stop()
    else:
      s1 = robot.line_read(1)
      s2 = robot.line_read(2)
      s3 = robot.line_read(3)
      s4 = robot.line_read(4)
      s5 = robot.line_read(5)
      n = ((s1 + s2) + (s3 + s4)) + s5
      lech = (s4 + 2 * s5) - (s2 + 2 * s1)
      if n >= 4:
        mat = 0
        if tren_vach == 0:
          vach = vach + 1
          tren_vach = 1
        if vach >= 3:
          await robot.stop()
        else:
          await robot.move('forward', 20)
      elif n == 0:
        mat = mat + 1
        if mat > 20:
          await robot.stop()
        elif cu > 0:
          await robot.set_wheels(20, -10)
        elif cu < 0:
          await robot.set_wheels(-10, 20)
      else:
        mat = 0
        tren_vach = 0
        cu = lech
        await robot.set_wheels(20 + 8 * lech, 20 - 8 * lech)

async def setup():
  global s1, s2, s3, s4, s5, n, lech, cu, mat, vach, tren_vach
  print('App started')
  await robot.setup(E1, E2)
  cu = 0
  mat = 0
  vach = 0
  tren_vach = 0

  create_task(task_forever())

async def main():
  await setup()
  while True:
    await asleep_ms(100)

run_loop(main())
