from pybricks.hubs import PrimeHub
from pybricks.pupdevices import Motor, ColorSensor
from pybricks.parameters import Color, Direction, Port
from pybricks.robotics import DriveBase
from pybricks.tools import wait, StopWatch

# ---------------------------------------------------------------
# MEDICAL KITS ONLY (the 10 cubes)
#   Trip 1: 6 cubes -> Hospital (H, top middle)
#   Trip 2: 2 cubes -> right Primary Care Centre (top right corner)
#   Trip 3: 2 cubes -> left  Primary Care Centre (top left corner)
# Points: 10 x 3 = 30, plus the +20 for 6/2/2 = 50.
#
# The robot needs a "bulldozer" scoop on the front: a U shape with
# side walls so the cubes don't slide out when it turns.
# Between trips, the robot comes back into the starting zone and
# WAITS. The rules let you put the next cubes in the scoop then
# (but you must NOT touch the robot or press any buttons).
# ---------------------------------------------------------------

# ===== SETTINGS TO CHECK / TUNE =====
LEFT_PORT = Port.B           # left wheel motor
RIGHT_PORT = Port.D          # right wheel motor
CLAW_PORT = Port.E           # claw motor (just held still - we only push)
COLOR1_PORT = Port.A         # colour sensor
COLOR2_PORT = Port.C         # colour sensor

BLACK_LINE = 30              # reflection below this = black tape
                             # (test: print(sensor.reflection()) on white & black)
PAST_LINE = 120              # mm to keep pushing AFTER the sensor finds the
                             # black line in front of H / PCC. Tune this!
WHEEL_DIAMETER = 56          # mm (SPIKE small wheel = 56, big wheel = 88)
AXLE_TRACK = 112             # mm between the middle of the two wheels

START_ON_RIGHT = True        # starting zone in the bottom-RIGHT corner?
                             # if it's bottom-LEFT on your table, set False

# Where the robot starts (middle of the robot, measured on the field)
# Field is 1143 wide. 0 = left wall. Starting zone is 663..1143.
START_X = 903                # middle of the starting zone

# Distances (mm), measured from the bottom wall upward
START_Y = 140                # middle of robot when it starts
LANE_Y = 880                 # safe sideways lane ABOVE all the cylinders
                             # (the black line in front of H/PCC is at ~981)

CENTER_X = 571               # middle of field = middle of hospital
PCC_RIGHT_X = 993            # middle of right PCC
PCC_LEFT_X = 150             # middle of left PCC

SPEED = 200                  # mm/s  (slower = cubes less likely to fall out)
TURN_RATE = 120              # deg/s
LOAD_TIME = 5000             # ms the robot waits for you to load cubes
# ====================================

hub = PrimeHub()
left = Motor(LEFT_PORT, Direction.COUNTERCLOCKWISE)
right = Motor(RIGHT_PORT)
claw = Motor(CLAW_PORT)
claw.hold()                  # keep the claw still so it doesn't flop around
color1 = ColorSensor(COLOR1_PORT)
color2 = ColorSensor(COLOR2_PORT)
robot = DriveBase(left, right, WHEEL_DIAMETER, AXLE_TRACK)
robot.settings(SPEED, SPEED, TURN_RATE, TURN_RATE)
robot.use_gyro(True)         # uses the hub gyro so turns are accurate

if not START_ON_RIGHT:       # mirror the whole field
    START_X = 1143 - START_X
    PCC_RIGHT_X, PCC_LEFT_X = 1143 - PCC_LEFT_X, 1143 - PCC_RIGHT_X
    CENTER_X = 1143 - CENTER_X


def drive_x(distance):
    """Facing north: go sideways by distance mm (+ = right), end facing north."""
    if distance == 0:
        return
    angle = 90 if distance > 0 else -90
    robot.turn(angle)
    robot.straight(abs(distance))
    robot.turn(-angle) #comment update


def deliver(target_x):
    """Start in starting zone facing north, push cubes into the zone
    at target_x, then come back to the same spot facing north."""
    # 1) out of start zone, then across to the middle of the field
    robot.straight(380 - START_Y)                      # just above start-zone tape
    drive_x(CENTER_X - START_X)
    # 2) up the middle (no cylinders here, black tape is flat - fine)
    robot.straight(LANE_Y - 380)
    # 3) along the top lane to the target
    drive_x(target_x - CENTER_X)
    # 4) push the cubes in: drive until a colour sensor sees the black
    #    line in front of the zone, then push a little further.
    #    This fixes any drift, so the cubes end up in the same spot every time.
    start = robot.distance()                          # remember where we were
    robot.drive(SPEED, 0)
    while color1.reflection() > BLACK_LINE and color2.reflection() > BLACK_LINE:
        if robot.distance() - start > 400:            # safety: never found line
            break
        wait(5)
    robot.straight(PAST_LINE)
    pushed = robot.distance() - start                 # how far we went in total
    wait(200)
    # 5) back out (cubes stay behind) and go home the same way
    robot.straight(-pushed)
    drive_x(CENTER_X - target_x)
    robot.straight(-(LANE_Y - 380))
    drive_x(START_X - CENTER_X)
    robot.straight(-(380 - START_Y))


def wait_for_loading(n):
    """Stand still in the starting zone so the team can put n cubes in."""
    robot.stop()
    hub.light.on(Color.ORANGE)
    hub.display.number(n)
    hub.speaker.beep(800, 150)
    wait(LOAD_TIME)
    hub.speaker.beep(1200, 150)
    hub.light.on(Color.GREEN)
    hub.display.off()


timer = StopWatch()

# Trip 1: robot starts with 6 cubes already in the scoop
deliver(CENTER_X)

# Trip 2: 2 cubes to the right PCC
wait_for_loading(2)
deliver(PCC_RIGHT_X)

# Trip 3: 2 cubes to the left PCC
wait_for_loading(2)
deliver(PCC_LEFT_X)

robot.stop()
hub.speaker.beep(1500, 500)
print("Done in", timer.time() / 1000, "s")