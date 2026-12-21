# Python that app.ohstem.vn (Blockly 8.0.1) generated on 21/12/2026 from a program built with the VISION BOT
# blocks under "khi Yolo UNO khởi động" (extension installed from a zip of branch feat/blocks).
# Run on the simulation: nice -n 10 python3 tests/sim_blocks.py --ohstem
from vbot import *
from yolo_uno import *

mau = None

async def setup():
  global mau
  print('App started')
  await robot.setup(E1, E2)
  await robot.move_distance('forward', 30, 50)
  await robot.turn_angle('right', 90, 50)
  await robot.gripper('close')
  await robot.move('forward', 50)
  while not robot.sonar_cm() < 20:
    await asleep_ms(25)
  await robot.stop()
  mau = robot.color()
  if robot.is_color(mau) or robot.line_match(0, 1, 1, 0, 0):
    await robot.set_wheels(30, -30)

async def main():
  await setup()
  while True:
    await asleep_ms(100)

run_loop(main())
