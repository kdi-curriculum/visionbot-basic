// VISION BOT (visionbot-basic): English texts. Block design: docs/decisions.md Q4-Q15, docs/step3-blocks.md.
Blockly.Msg.VBOT_FORWARD = "forward";
Blockly.Msg.VBOT_BACKWARD = "backward";
Blockly.Msg.VBOT_LEFT = "left";
Blockly.Msg.VBOT_RIGHT = "right";
Blockly.Msg.VBOT_TURN_LEFT = "turn left";
Blockly.Msg.VBOT_TURN_RIGHT = "turn right";

Blockly.Msg.VBOT_SETUP = "%1 set up Vision Bot left wheel %2 right wheel %3";
Blockly.Msg.VBOT_SETUP_TOOLTIP = "Choose the wheel ports and calibrate the angle sensor for about 1 second (keep the robot still).";
Blockly.Msg.VBOT_SET_SPEED = "%1 set speed %2";
Blockly.Msg.VBOT_SET_SPEED_TOOLTIP = "Speed 0-100 of the move and turn commands that follow; 50 when not set.";
Blockly.Msg.VBOT_MOVE_CM = "%1 move %2 %3 cm";
Blockly.Msg.VBOT_MOVE_CM_TOOLTIP = "Drive straight for the distance (measured by the encoders) at the set speed; waits until done.";
Blockly.Msg.VBOT_TURN = "%1 turn %2 %3 degrees";
Blockly.Msg.VBOT_TURN_TOOLTIP = "Turn in place by the angle (angle sensor) at the set speed; waits until done.";
Blockly.Msg.VBOT_MOVE_SECONDS = "%1 move %2 for %3 seconds";
Blockly.Msg.VBOT_MOVE_SECONDS_TOOLTIP = "Drive or turn for some seconds at the set speed, then stop.";
Blockly.Msg.VBOT_MOVE_START = "%1 start moving %2";
Blockly.Msg.VBOT_MOVE_START_TOOLTIP = "Keep driving or turning at the set speed until another move command or stop.";

Blockly.Msg.VBOT_MOVE_DISTANCE = "%1 move %2 %3 cm speed %4";
Blockly.Msg.VBOT_MOVE_DISTANCE_TOOLTIP = "Drive straight for the distance (measured by the encoders), speed 0-100; waits until done.";
Blockly.Msg.VBOT_TURN_ANGLE = "%1 turn %2 %3 degrees speed %4";
Blockly.Msg.VBOT_TURN_ANGLE_TOOLTIP = "Turn in place by the angle (angle sensor), speed 0-100; waits until done.";
Blockly.Msg.VBOT_MOVE_TIME = "%1 move %2 speed %3 for %4 seconds";
Blockly.Msg.VBOT_MOVE_TIME_TOOLTIP = "Move in the chosen direction for some seconds, speed 0-100, then stop.";
Blockly.Msg.VBOT_MOVE = "%1 move %2 speed %3";
Blockly.Msg.VBOT_MOVE_TOOLTIP = "Keep moving in the chosen direction, speed 0-100, until another move command or stop.";
Blockly.Msg.VBOT_SET_WHEELS = "%1 run left wheel %2 right wheel %3";
Blockly.Msg.VBOT_SET_WHEELS_TOOLTIP = "Set each wheel speed from -100 to 100 (negative runs backwards), keeps running.";
Blockly.Msg.VBOT_STOP = "%1 stop";
Blockly.Msg.VBOT_STOP_TOOLTIP = "Brake then release both wheels, cut any running command (gripper too).";
Blockly.Msg.VBOT_DISTANCE = "%1 distance travelled (cm)";
Blockly.Msg.VBOT_DISTANCE_TOOLTIP = "Centimetres travelled since setup or reset, going backwards decreases it.";
Blockly.Msg.VBOT_ANGLE = "%1 angle turned (degrees)";
Blockly.Msg.VBOT_ANGLE_TOOLTIP = "Degrees turned since setup or reset, turning right is positive.";
Blockly.Msg.VBOT_RESET = "%1 reset distance and angle to 0";
Blockly.Msg.VBOT_RESET_TOOLTIP = "Set the distance travelled and the robot angle back to 0.";

Blockly.Msg.VBOT_SETUP_GRIPPER = "%1 set up gripper on port %2";
Blockly.Msg.VBOT_SETUP_GRIPPER_TOOLTIP = "Choose the port of the gripper motor; without this block the gripper is on M3.";
Blockly.Msg.VBOT_OPEN = "open";
Blockly.Msg.VBOT_CLOSE = "close";
Blockly.Msg.VBOT_GRIPPER = "%1 %2 gripper for %3 seconds";
Blockly.Msg.VBOT_GRIPPER_TOOLTIP = "Stop the robot, then open or close the gripper for the given seconds (5 at most), then turn the gripper motor off.";

Blockly.Msg.VBOT_LINE_SEEN = "line";
Blockly.Msg.VBOT_LINE_NONE = "no line";
Blockly.Msg.VBOT_LINE_DETECT = "%1 line seen %2 %3 %4 %5 %6";
Blockly.Msg.VBOT_LINE_DETECT_TOOLTIP = "True when the 5 line eyes (S1 to S5) see exactly the chosen pattern (black dot: line).";
Blockly.Msg.VBOT_LINE_READ = "%1 eye %2 sees the line";
Blockly.Msg.VBOT_LINE_READ_TOOLTIP = "1 (true) when the chosen line eye is on the line, 0 (false) on the background.";

Blockly.Msg.VBOT_SONAR_READ = "%1 distance in front (cm)";
Blockly.Msg.VBOT_SONAR_READ_TOOLTIP = "Distance to the object in front (cm), 999 when nothing is measured.";
Blockly.Msg.VBOT_SONAR_COMPARE = "%1 object in front %2 %3 cm";
Blockly.Msg.VBOT_SONAR_COMPARE_TOOLTIP = "Compare the distance to the object in front with the number of cm.";
Blockly.Msg.VBOT_NEARER = "closer than";
Blockly.Msg.VBOT_FARTHER = "farther than";

Blockly.Msg.VBOT_RED = "red";
Blockly.Msg.VBOT_GREEN = "green";
Blockly.Msg.VBOT_BLUE = "blue";
Blockly.Msg.VBOT_COLOR_READ = "%1 color seen";
Blockly.Msg.VBOT_COLOR_READ_TOOLTIP = "Colour the sensor sees now; store it in a variable to teach the robot a colour.";
Blockly.Msg.VBOT_COLOR_IS = "%1 sees a color like %2";
Blockly.Msg.VBOT_COLOR_IS_TOOLTIP = "True when the colour seen is close to the attached value (usually a variable stored from the 'color seen' block).";
Blockly.Msg.VBOT_COLOR_IS_BUILTIN = "%1 sees color %2";
Blockly.Msg.VBOT_COLOR_IS_BUILTIN_TOOLTIP = "True when the sensor sees the chosen colour, no learning needed.";

Blockly.Msg.VBOT_BOTH = "both";
Blockly.Msg.VBOT_TURN_WHEEL = "%1 turn wheel %2 %3 %4 revolutions speed %5";
Blockly.Msg.VBOT_TURN_WHEEL_TOOLTIP = "Lift the wheels off the table first! Turns only the chosen wheel by exactly this many revolutions of its encoder, speed 0-100; waits until done.";
Blockly.Msg.VBOT_BATTERY = "%1 battery voltage (V)";
Blockly.Msg.VBOT_BATTERY_TOOLTIP = "Battery voltage: below 6.5 V is a weak battery, about 0 means the battery switch is off, -1 means the motor driver does not answer.";
