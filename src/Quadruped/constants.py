import numpy as np	

class Creep:
    def __init__(self):
        # Creep Parameters
        self.DEFAULT_X = 9      # was 7: wider stance, more margin (tuned in sim/)
        self.DEFAULT_Z = -17    # was -18: keeps the femur servos off their 0/180 limit
        self.Y_MAX = 5
        self.Y_MIN = -2
        self.Y_MEAN = (self.Y_MIN+self.Y_MAX)/2  
        self.Z_STEP_UP_HEIGHT = -12
        self.totalShiftSize = (self.Y_MAX-self.Y_MIN)/2
        self.TURN_FACTOR = 0.5  # CREEP_TURN_LEFT/RIGHT: inner legs take (1-0.5) of the stride
        self.MAX_TURN_FACTOR = 0.6  # sharper creep turns tip over in sim (0.75: CoM out 1.5% of the time)
        self.stanceIncrements = 1.0
        # Delays
        self.shiftAllInterDelay = 0.01

class Trot:	
    def __init__(self):
        # Trot Parameters
        self.DEFAULT_X = 11     # was 7: wider stance rocks less (tuned in sim/)
        self.DEFAULT_Z = -17    # was -18
        self.Y_MAX = 5
        self.Y_MIN = -2
          
        self.Z_STEP_UP_HEIGHT = -15     # was -12: 2 cm foot lift; no femur servo clamping

        self.trotDelay = 0.25   # was 0.2


class SpotRotate:
    def __init__(self):
        # Spot-rotate (turn on the spot) Parameters (Quadruped.SpotRotate); stance height/width as in Creep.
        # Each foot travels Y_MIN..Y_MAX (cm) along the turn.  The left legs' y runs the other
        # way, and leg A's yaw servo has only ~20 deg of travel towards -y (FixedPoint 20), so
        # the stride is 5 cm rather than the creep's 7 to keep every yaw servo off its stop.
        self.Y_MAX = 2.5
        self.Y_MIN = -2.5

class CreepSide:
    def __init__(self):
        # Sideways creep (crab walk, Quadruped.CreepSide): each foot travels Y_MIN..Y_MAX (cm)
        # along its own y axis, in the sense that pushes the body sideways.  Leg A's y runs to
        # -Y_MAX in one direction, and its yaw servo has only ~20 deg towards -y, so the stride
        # is 5 cm like the spot rotate's.
        self.Y_MAX = 2.5
        self.Y_MIN = -2.5

class SlopeLevel:
    def __init__(self):
        # Slope levelling (Quadruped.levelBody): stance height per leg from the IMU, so the body
        # stays level on an incline.  Applied at the start of each gait cycle when
        # Quadruped.slopeLevelling is True (creep, creep turn, sideways creep, spot rotate).
        self.GAIN = 0.8         # fraction of the measured tilt corrected per cycle (integral)
        self.MAX_ANGLE = 20     # deg, cap on the correction (anti wind-up)
        # Leg z range (cm).  Shorter than -17 and leg D's femur servo hits its stop while the
        # foot is lifted 3 cm; past -23 the leg is close to straight (IK still ok at -23, no clamps).  So levelling
        # only lengthens the downhill legs: the shortest leg stays at Z_TOP.
        self.Z_TOP = -17
        self.Z_BOTTOM = -23
        self.STEP_HEIGHT = 3    # cm lift above each leg's own stance height
        # Feet relative to the body centre (cm): hips at (+-11.2, +-11.6), feet 9 cm further
        # out along the diagonal.  Order A (front left), B (rear left), C (rear right), D (front right).
        self.FOOT_X = [17.6, -17.6, -17.6, 17.6]
        self.FOOT_Y = [18.0, 18.0, -18.0, -18.0]
        # IMU convention (as Core/IMU.read in the sim): pitch > 0 = nose down, roll > 0 = left
        # side up.  Flip a sign here if the robot's IMU is mounted differently.
        self.PITCH_SIGN = 1
        self.ROLL_SIGN = 1


# Dynamic Leg Placing Params
# Pins for BumpSwitch
BUMPA=18
BUMPB=17
BUMPC=22
BUMPD=27

dropDownMax = -22
dropDownIncrements=0.2
dropDownDelay=0.05      # was 0.1 (the search now starts at the lift height, 2 cm higher)
# Touch-down detection (Leg.StepInY_feedback), as rise of the stepping leg's corner of the body, cm
touchDownSettle = 0.15  # s: wait after the swing, before the reference IMU reading
touchDownStart = 0.2    # corner rise taken as the start of contact (~3x the averaged IMU noise)
touchDownRise = 0.35    # corner rise that confirms the touch-down (~0.8 deg of tilt)
touchDownConfirm = 2    # checks in a row above touchDownRise
touchDownBaselineReads = 6  # IMU readings averaged for the reference (12.5 ms apart)
touchDownReads = 3      # IMU readings averaged per check, spread over dropDownDelay
touchDownClearance = 1.5  # gaits.creep.hold_body_height: each stance leg at least this far below its lift height
touchDownHoldGain = 0.5  # gaits.creep.hold_body_height: fraction of the height error corrected per placement
touchDownPreload = 0.2  # foot stays this far below the start of contact, to carry weight


# Servo Props
servoId = [6,4,3,
            9,8,7,
            9,2,12,
            4,3,15]

#Set-Point of Each Servo
# FixedPoints = [91 - 45,40 + 50,116,
#                 94 + 45,51 + 50,0,
#                 98 -45,49 + 50,90, 
#                 103+45,50 + 50,0 ]

FixedPoints = [20,95 ,100,
              112,95 ,85,
                55,95 ,95, 
                43,111 ,110 ]  

# Direction of Motion
dirVector = [ 1,1,1,
              1,1,1,
              -1,-1,-1,
            1,1,1,]

# Venom Props

linkLength = [5.5,0,7.6,16.3]
# linikLength = [1,0,1,1]



# Servo driver boards (PCA9685 on I2C): opened by initHardware(), which Quadruped.setParams()
# calls, so importing this module (or Quadruped) needs no hardware.
kit1 = None     # address 0x40: legs C, D
kit2 = None     # address 0x41: legs A, B

def initHardware():
    """Open the I2C bus and the two servo boards (once)."""
    global kit1, kit2
    if kit1 is not None:
        return
    import board
    import busio
    from adafruit_servokit import ServoKit
    i2c = busio.I2C(board.SCL_1,board.SDA_1)
    print("Connecting to the I2C Bus......")
    kit1 = ServoKit(channels=16,i2c=i2c,address=0x40)
    kit2= ServoKit(channels=16,i2c=i2c,address=0x41)
    print("I2C Bus Connected.")

# Reference Constants
A = 0
B = 1
C = 2
D = 3
TOP = 0
MIDDLE = 1
BOTTOM = 2

CREEP = 0
TROT = 1
TROT_BACK=2
CREEP_DYN=3
SPOT_ROTATE_LEFT=4     # spot rotate: turn on the spot (Quadruped.SpotRotate), counter-clockwise seen from above
SPOT_ROTATE_RIGHT=5    # spot rotate, clockwise
CREEP_TURN_LEFT=6    # creep forward while turning left  (Quadruped.CreepTurn)
CREEP_TURN_RIGHT=7   # creep forward while turning right
CREEP_SIDE_LEFT=8    # sideways creep (crab walk) to the left  (Quadruped.CreepSide)
CREEP_SIDE_RIGHT=9   # sideways creep to the right
