# Gait and touch-down parameters: config.py

# Pins for BumpSwitch
BUMPA=18
BUMPB=17
BUMPC=22
BUMPD=27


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
