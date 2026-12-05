import sys, os
_HERE = os.path.dirname(os.path.abspath(__file__))     # imports work from any working directory
for _p in (_HERE, os.path.join(_HERE, "Core"), os.path.join(_HERE, "unit_Tests")):
    if _p not in sys.path:
        sys.path.insert(0, _p)

from constants import *
import constants
import pwmServo as servo
import kinematics as ik
import math
from helpers import *
import JGpio as gpio
from hardware import RealHardware
from runner import drive


class Quadruped:
    def __init__(self,servoIndexes=None,hw=None):
        # hw: servo boards, IMU and clock (hardware.py); the robot's own by default
        self.hw = hw if hw is not None else RealHardware()
        servo.init()                                #Open Port and Set Baud Rate
        self.Legs = [Leg(),Leg(),Leg(),Leg()]
        for leg in self.Legs:
            leg.hw = self.hw
        lv = SlopeLevel()
        for n in (A,B,C,D):             # foot position, for the touch-down feedback (StepInY_feedback)
            self.Legs[n].footX, self.Legs[n].footY = lv.FOOT_X[n], lv.FOOT_Y[n]
        if servoIndexes!=None:
            self.setID(servoIndexes)

        # Setup the GAIT Pattern Variables
        self.setDefaults()
            

    def setDefaults(self):
        self.creep = Creep()
        self.trot = Trot()
        self.spotRotate = SpotRotate()
        self.creepSide = CreepSide()
        self.slopeLevel = SlopeLevel()
        self.slopeLevelling = False     # True: levelBody() before each creep / side / spot cycle
        self.levelPitch = 0.0           # current body correction (deg), built up from the IMU
        self.levelRoll = 0.0

    def setID(self,ID):
        for i in range(0,4):
                self.Legs[i].setIDs(ID[i*3:i*3+3])

    def setParams(self,dirParams,fixedPtsParams):
        for i in range(0,4):
                self.Legs[i].setParams(dirParams[i*3:i*3+3],fixedPtsParams[i*3:i*3+3])
        
        self.Legs[A].setKit(self.hw.kit2)       # the boards open on first use
        self.Legs[B].setKit(self.hw.kit2)
        self.Legs[C].setKit(self.hw.kit1)
        self.Legs[D].setKit(self.hw.kit1)



    def stanceBackward(self,totalShift,diffFactor=None):
        #Push the Legs Backwards Together i.e Push THe Bot Forward   (Creep Gait)
        # If Differential_Factor -> 1 then there is no push from either side of the Leg
        # If Differential_Factor -> 0 then there is slow Differential Turning from either Side of the Leg
        
            # Calculate the Destination Y  Position
        # For Non Turning Part (differential Factor == 0)
        if diffFactor==None:        
            self.creep.currentYa = self.creep.currentYa - totalShift 
            self.creep.currentYb = self.creep.currentYb - totalShift 
            self.creep.currentYc = self.creep.currentYc - totalShift 
            self.creep.currentYd = self.creep.currentYd - totalShift
        else:  # For Differential Turning ( -1  <->  +1)
            if diffFactor>=0:       
                #Turn Left
                self.creep.currentYa = self.creep.currentYa - totalShift 
                self.creep.currentYb = self.creep.currentYb - totalShift*(1-abs(diffFactor))
                self.creep.currentYc = self.creep.currentYc - totalShift*(1-abs(diffFactor))
                self.creep.currentYd = self.creep.currentYd - totalShift 
            else:
                #Turn Right
                self.creep.currentYa = self.creep.currentYa - totalShift*(1-abs(diffFactor))
                self.creep.currentYb = self.creep.currentYb - totalShift
                self.creep.currentYc = self.creep.currentYc - totalShift
                self.creep.currentYd = self.creep.currentYd - totalShift*(1-abs(diffFactor)) 
        
        
        # Write the Input Position to the Legs
        self.Legs[A].setLegPos(self.creep.DEFAULT_X ,self.creep.currentYa , self.Legs[A].z)
        self.Legs[B].setLegPos(self.creep.DEFAULT_X ,self.creep.currentYb , self.Legs[B].z)
        self.Legs[C].setLegPos(self.creep.DEFAULT_X ,self.creep.currentYc , self.Legs[C].z)
        self.Legs[D].setLegPos(self.creep.DEFAULT_X ,self.creep.currentYd  ,self.Legs[D].z)

    def go2CreepStartPosition(self):
        # Starting Position for Creep Position
        self.spotRotateDirection = None       # feet back in the creep stance (SpotRotate() re-reads them)
        
        self.Legs[A].setLegPos(self.creep.DEFAULT_X, self.creep.Y_MIN,self.creep.DEFAULT_Z)
        self.Legs[B].setLegPos(self.creep.DEFAULT_X,-self.creep.Y_MIN,self.creep.DEFAULT_Z)
        self.Legs[C].setLegPos(self.creep.DEFAULT_X,-self.creep.Y_MEAN,self.creep.DEFAULT_Z)
        self.Legs[D].setLegPos(self.creep.DEFAULT_X,self.creep.Y_MEAN,self.creep.DEFAULT_Z)
        

        self.creep.currentYa =  self.creep.Y_MIN
        self.creep.currentYb = -self.creep.Y_MIN
        self.creep.currentYc = -self.creep.Y_MEAN
        self.creep.currentYd = self.creep.Y_MEAN

        self.Legs[A].z=self.creep.DEFAULT_Z
        self.Legs[B].z=self.creep.DEFAULT_Z
        self.Legs[C].z=self.creep.DEFAULT_Z
        self.Legs[D].z=self.creep.DEFAULT_Z

    def strideRanges(self,Y_MAX,Y_MIN,diffFactor=None):
        # Foot range (y from, y to) of the left and right legs for Creep / Trot.  diffFactor
        # turns by shortening one side's stride: > 0 the right side's, < 0 the left side's.
        # Returns left_Y_MAX, left_Y_MIN, right_Y_MAX, right_Y_MIN.
        if diffFactor==None:
            return Y_MAX, Y_MIN, Y_MAX, Y_MIN
        if diffFactor>=0:       #Turn Right
            return Y_MAX, Y_MIN, Y_MAX*(1.0-diffFactor)/2, Y_MIN*(1.0-diffFactor)/2
        #Turn Left
        return Y_MAX*(1.0+diffFactor)/2, Y_MIN*(1.0+diffFactor)/2, Y_MAX, Y_MIN

    def Trot(self,diffFactor=None,direction=1):
        left_Y_MAX,left_Y_MIN,right_Y_MAX,right_Y_MIN = self.strideRanges(self.trot.Y_MAX,self.trot.Y_MIN,diffFactor)

        if direction <0:        # Change the Direction of Motion 
            # Swap the right_Y and Left Y
            right_Y_MAX,right_Y_MIN = right_Y_MIN,right_Y_MAX
            left_Y_MAX,left_Y_MIN = left_Y_MIN,left_Y_MAX

        # Step 1 - Step Leg B And D Forward and PushBack Leg A and C Back
        yield from self.trotHalf(swing=[(B,right_Y_MIN,right_Y_MAX),(D,-left_Y_MAX,-left_Y_MIN)],
                      push=[(A,left_Y_MIN),(C,-right_Y_MAX)])
        # Step 2 - Step Leg A And C Forward and PushBack Leg B and D Back
        yield from self.trotHalf(swing=[(A,left_Y_MIN,left_Y_MAX),(C,-right_Y_MAX,-right_Y_MIN)],
                      push=[(B,right_Y_MIN),(D,-left_Y_MAX)])

    def trotHalf(self,swing,push):
        # Half a trot cycle: the swing pair [(leg, from_y, to_y)] steps forward while the other
        # pair [(leg, y)] pushes back.
        t = self.trot
        for n,from_y,to_y in swing:         # Pickup the Leg
            self.Legs[n].setLegPos(t.DEFAULT_X,from_y,t.Z_STEP_UP_HEIGHT)
        yield t.trotDelay
        for n,from_y,to_y in swing:         # Rotate Top
            self.Legs[n].setLegPos(t.DEFAULT_X,to_y,t.Z_STEP_UP_HEIGHT)
        for n,y in push:                    # Push the other pair back
            self.Legs[n].setLegPos(t.DEFAULT_X,y,t.DEFAULT_Z)
        yield t.trotDelay
        for n,from_y,to_y in swing:         # Drop Down the Leg
            self.Legs[n].setLegPos(t.DEFAULT_X,to_y,t.DEFAULT_Z)
        yield t.trotDelay

    def creepSequence(self,swing,shift):
        # The creep's leg order and pauses, shared by Creep, Creep_w_bump and CreepTurn:
        # step leg A forward, shift the body, step C and D, shift again, step B.
        # swing(n) steps leg n forward (and records its new y); shift() moves the body forward.
        yield from swing(A)
        yield 0.1
        shift()
        yield 0.1
        yield from swing(C)
        yield 0.1
        yield from swing(D)
        yield 0.1
        shift()
        yield 0.1       # let the body shift over A,C,D before B lifts (else it tips toward B)
        yield from swing(B)
        yield 0.1

    def setCreepY(self,n,y):
        setattr(self.creep, ("currentYa","currentYb","currentYc","currentYd")[n], y)

    def getCreepY(self,n):
        return getattr(self.creep, ("currentYa","currentYb","currentYc","currentYd")[n])

    def Creep(self,diffFactor=None,feedback=False):
        # Static creep gait, one leg at a time.  feedback=True (CREEP_DYN, Creep_w_bump): each
        # foot finds the ground with the IMU (Leg.StepInY_feedback), and the body height is held.
        left_Y_MAX,left_Y_MIN,right_Y_MAX,right_Y_MIN = self.strideRanges(self.creep.Y_MAX,self.creep.Y_MIN,diffFactor)
        stride = {A:(left_Y_MIN,left_Y_MAX), D:(left_Y_MIN,left_Y_MAX),
                  B:(-right_Y_MAX,-right_Y_MIN), C:(-right_Y_MAX,-right_Y_MIN)}
        def swing(n):
            if feedback:
                yield from self.Legs[n].StepInY_feedback(*stride[n])
            else:
                yield from self.Legs[n].StepInY(*stride[n])
            self.setCreepY(n,stride[n][1])
            if feedback:
                self.holdBodyHeight()
        yield from self.creepSequence(swing, lambda: self.stanceBackward(self.creep.totalShiftSize,diffFactor))

    def Creep_w_bump(self,diffFactor=None):
        # CREEP_DYN: the creep with touch-down feedback on every foot
        yield from self.Creep(diffFactor,feedback=True)

    def holdBodyHeight(self):
        # CREEP_DYN: each leg's stance height comes from its own touch-down, so on its own the
        # body height drifts: a leg placed short lowers the body, the next foot then touches
        # sooner and is placed short too, until every leg sits at the lift height and the feet
        # no longer clear the ground.  So after each placement the four legs move together to
        # keep their mean at the creep stance height; the differences between them, which
        # follow the ground, stay.  Each leg stays within dropDownMax and touchDownClearance
        # below its lift height.
        y = [self.creep.currentYa, self.creep.currentYb, self.creep.currentYc, self.creep.currentYd]
        shift = touchDownHoldGain*(self.creep.DEFAULT_Z - sum(leg.z for leg in self.Legs)/4)
        for n in (A,B,C,D):
            leg = self.Legs[n]
            leg.z = max(dropDownMax, min(leg.Z_STEP_UP_HEIGHT - touchDownClearance, leg.z + shift))
            leg.setLegPos(self.creep.DEFAULT_X, y[n], leg.z)

    def spotRotateLegY(self,leg,theta,direction):
        # Leg-frame y for a tangential foot offset theta (cm, + = along the turn).  Each leg's y
        # axis is square to its diagonal, i.e. tangential to the body; the left legs (A,B) and
        # right legs (C,D) must push in opposite y senses for the pushes to add up to a yaw.
        side = -1 if leg in (A,B) else 1
        return side*direction*theta

    def SpotRotate(self,direction=1):
        # Spot rotate (turn on the spot): direction +1 = left (counter-clockwise from above), -1 = right.
        # A creep that rotates instead of translating: one leg at a time steps forward along
        # the turn, then all four feet push back a quarter stride (the body yaws).  The legs
        # swing in order round the body (A,B,C,D for left, D,C,B,A for right), starting with
        # the leg furthest behind, so the lifted leg's two neighbours are always the most
        # advanced feet and the CoM stays inside the three feet on the ground (sim/: >= 0.75 cm
        # on the first cycle from the creep stance, ~1.9 cm after).  No re-planting needed.
        if getattr(self,'spotRotateDirection',None) != direction:
            # Entering the spot rotate: where are the feet now, as offsets along the turn?
            if getattr(self,'spotRotateDirection',None) is None:
                y = {A:self.creep.currentYa, B:self.creep.currentYb, C:self.creep.currentYc, D:self.creep.currentYd}
            else:
                y = {n:self.spotRotateLegY(n,self.spotRotateTheta[n],self.spotRotateDirection) for n in (A,B,C,D)}
            self.spotRotateTheta = {n:self.spotRotateLegY(n,y[n],direction) for n in (A,B,C,D)}   # spotRotateLegY is its own inverse
            cycle = [A,B,C,D] if direction>0 else [D,C,B,A]
            k = cycle.index(min(cycle, key=lambda n:self.spotRotateTheta[n]))
            self.spotRotateOrder = cycle[k:]+cycle[:k]
            self.spotRotateDirection = direction
        sign = {n:self.spotRotateLegY(n,1,direction) for n in (A,B,C,D)}
        yield from self.quarterPushCycle(self.spotRotateOrder, sign, self.spotRotateTheta, self.spotRotate.Y_MIN, self.spotRotate.Y_MAX)

    def CreepTurn(self,diffFactor):
        # Creep forward while turning: diffFactor in (0, 1] turns right, [-1, 0) turns left
        # (same sign convention as Creep/Trot).  The legs on the inside of the turn take a
        # shorter stride, (1-|diffFactor|) of the full one.  |diffFactor| is capped at
        # Creep.MAX_TURN_FACTOR: sharper than that the CoM leaves the support (sim/); turn on the
        # spot with SpotRotate instead.  Creep(diffFactor) shortens A,D against B,C - the front pair
        # against the rear pair - which does not steer; here the split is by side: A,B left,
        # C,D right.  Same swing order, pauses and body shifts as Creep(); each foot's range
        # is the creep's own range shrunk about its middle, so the stance stays creep-like.
        inner = 1.0-min(abs(diffFactor),self.creep.MAX_TURN_FACTOR)
        scale = {A:inner, B:inner, C:1.0, D:1.0} if diffFactor<0 else {A:1.0, B:1.0, C:inner, D:inner}
        mean = self.creep.Y_MEAN
        def rng(n):
            # (from_y, to_y) of leg n's swing; A,D step over [Y_MIN, Y_MAX], B,C over its mirror
            lo = mean-scale[n]*(mean-self.creep.Y_MIN)
            hi = mean+scale[n]*(self.creep.Y_MAX-mean)
            return (lo,hi) if n in (A,D) else (-hi,-lo)
        def shiftAll():
            shift = self.creep.totalShiftSize
            self.creep.currentYa -= shift*scale[A]
            self.creep.currentYb -= shift*scale[B]
            self.creep.currentYc -= shift*scale[C]
            self.creep.currentYd -= shift*scale[D]
            self.Legs[A].setLegPos(self.creep.DEFAULT_X,self.creep.currentYa,self.Legs[A].z)
            self.Legs[B].setLegPos(self.creep.DEFAULT_X,self.creep.currentYb,self.Legs[B].z)
            self.Legs[C].setLegPos(self.creep.DEFAULT_X,self.creep.currentYc,self.Legs[C].z)
            self.Legs[D].setLegPos(self.creep.DEFAULT_X,self.creep.currentYd,self.Legs[D].z)

        def swing(n):
            yield from self.Legs[n].StepInY(self.getCreepY(n),rng(n)[1])
            self.setCreepY(n,rng(n)[1])
        yield from self.creepSequence(swing, shiftAll)

    def CreepSide(self,direction=1):
        # Sideways creep (crab walk): direction +1 = left, -1 = right; the heading does not change.
        # Each leg's y axis is tangential (45 deg to the body), so a foot moving along its y also
        # moves sideways.  For the body to go left every foot pushes right: A and C push towards
        # +y, B and D towards -y (sign[n] below; flipped for right).  Same scheme as SpotRotate:
        # one leg at a time steps to the front of its range, then all four feet push back a
        # quarter stride.  Swing order is the crawl order seen facing the way it walks (rear,
        # front on one side, then rear, front on the other), starting with the leg furthest
        # behind, so it can start from wherever the feet are (creep stance, a spot rotate, ...).
        sign = {A:-direction, B:direction, C:-direction, D:direction}
        cycle = [C,B,D,A] if direction>0 else [A,D,B,C]
        y = {A:self.creep.currentYa, B:self.creep.currentYb, C:self.creep.currentYc, D:self.creep.currentYd}
        p = {n:sign[n]*y[n] for n in (A,B,C,D)}          # progress along the walk; the push lowers it
        k = cycle.index(min(cycle, key=lambda n:p[n]))
        yield from self.quarterPushCycle(cycle[k:]+cycle[:k], sign, p, self.creepSide.Y_MIN, self.creepSide.Y_MAX)
        self.spotRotateDirection = None

    def quarterPushCycle(self,order,sign,p,Y_MIN,Y_MAX):
        # One cycle of SpotRotate / CreepSide: each leg in `order` steps to the front of its
        # range, then all four feet push back a quarter stride, which moves the body.  p[n] is
        # leg n's progress along the motion (updated in place); its leg-frame y is sign[n]*p[n].
        quarter = (Y_MAX-Y_MIN)/4
        for n in order:
            # Step the leg to the front of its range
            yield from self.Legs[n].StepInY(sign[n]*p[n], sign[n]*Y_MAX)
            p[n] = Y_MAX
            yield 0.1
            # All four feet push back a quarter stride: the body moves
            for m in (A,B,C,D):
                p[m] -= quarter
                self.Legs[m].setLegPos(self.creep.DEFAULT_X, sign[m]*p[m], self.Legs[m].z)
            yield 0.1
        # Keep the creep's record of the feet current (the other gaits start from it)
        for n in (A,B,C,D):
            self.setCreepY(n,sign[n]*p[n])

    def levelBody(self):
        # Slope levelling: keep the body level on an incline by giving each leg its own stance
        # height.  The IMU's remaining pitch / roll is added to the correction (an integral
        # controller: GAIN of the error per call), and each leg's z follows the ground height
        # under its foot: z = -x*tan(pitch) + y*tan(roll) for a foot at (x, y) from the centre.
        # The legs can only get longer than Z_TOP (see SlopeLevel), so the shortest leg stays
        # at Z_TOP and the others lengthen, down to Z_BOTTOM; past that the body is levelled as
        # far as the legs reach.  The step lift stays STEP_HEIGHT above each leg's own stance.
        lv = self.slopeLevel
        _, pitch, roll = self.hw.imu_read()
        clamp = lambda v: max(-lv.MAX_ANGLE, min(lv.MAX_ANGLE, v))
        self.levelPitch = clamp(self.levelPitch + lv.GAIN*lv.PITCH_SIGN*pitch)
        self.levelRoll = clamp(self.levelRoll + lv.GAIN*lv.ROLL_SIGN*roll)
        tp, tr = math.tan(math.radians(self.levelPitch)), math.tan(math.radians(self.levelRoll))
        dz = [-lv.FOOT_X[n]*tp + lv.FOOT_Y[n]*tr for n in (A,B,C,D)]
        spread = max(dz) - min(dz)
        if spread > lv.Z_TOP - lv.Z_BOTTOM:
            # beyond what the legs can reach: scale the correction back to the reachable tilt,
            # and keep that (anti wind-up, so it reacts at once when the slope eases or reverses)
            f = (lv.Z_TOP - lv.Z_BOTTOM)/spread
            tp, tr, dz = tp*f, tr*f, [v*f for v in dz]
            self.levelPitch, self.levelRoll = math.degrees(math.atan(tp)), math.degrees(math.atan(tr))
        top = max(dz)
        y = [self.creep.currentYa, self.creep.currentYb, self.creep.currentYc, self.creep.currentYd]
        for n in (A,B,C,D):
            z = max(lv.Z_BOTTOM, lv.Z_TOP + dz[n] - top)
            self.Legs[n].z = z
            self.Legs[n].Z_STEP_UP_HEIGHT = z + lv.STEP_HEIGHT
            self.Legs[n].setLegPos(self.creep.DEFAULT_X, y[n], z)
        yield 0.3

    def walk(self,Mode,diffFactor=None):
        self.go2CreepStartPosition()
        # input("Press Enter")
        while True:
            if not self.walkOnce(Mode,diffFactor=diffFactor):
                quit()

    def walkOnce(self,Mode,command=None,diffFactor=None):
        # One gait cycle of Mode, run to the end (blocking).  Returns False if Mode is not a gait.
        return drive(self.cycle(Mode,diffFactor=diffFactor), self.hw.sleep)

    def cycle(self,Mode,diffFactor=None):
        # One gait cycle of Mode as a generator: it moves the servos and yields the seconds to
        # wait after each move (runner.drive() or a sim's own stepper does the waiting).  The
        # gaits (Creep, Trot, SpotRotate, ...) and Leg.StepInY* are all generators like this:
        # iterate them, or `yield from` them; calling one alone does nothing.
        # Returns False if Mode is not a gait.
        if self.slopeLevelling and Mode not in (TROT, TROT_BACK, CREEP_DYN):
            yield from self.levelBody()
        turn = self.creep.TURN_FACTOR if diffFactor is None else abs(diffFactor)
        gaits = {
            CREEP:             lambda: self.Creep(diffFactor),
            TROT:              lambda: self.Trot(diffFactor),
            TROT_BACK:         lambda: self.Trot(diffFactor,direction=-1),
            CREEP_DYN:         lambda: self.Creep_w_bump(diffFactor),
            CREEP_TURN_LEFT:   lambda: self.CreepTurn(-turn),
            CREEP_TURN_RIGHT:  lambda: self.CreepTurn(turn),
            SPOT_ROTATE_LEFT:  lambda: self.SpotRotate(1),
            SPOT_ROTATE_RIGHT: lambda: self.SpotRotate(-1),
            CREEP_SIDE_LEFT:   lambda: self.CreepSide(1),
            CREEP_SIDE_RIGHT:  lambda: self.CreepSide(-1),
        }
        if Mode not in gaits:
            print("Walking Mode is Not Specified")
            return False
        yield from gaits[Mode]()
        return True


class Leg:
    def __init__(self,ID = None):
        self.joints = [servo.pwmServo(),servo.pwmServo(),servo.pwmServo()]

        if (ID != None):
            self.setIDs(ID)
    
        self.Z_STEP_UP_HEIGHT = -14     # was -13: 3 cm creep lift (tuned in sim/)
        self.STEP_UP_DELAY = 0.2        # was 0.25

        self.hw = None                  # set by Quadruped: the IMU and the clock
        self.BUMP_STATUS=False
        self.bumpPin=None


    def setIDs(self,ID):
        self.joints[TOP].setIndex(ID[TOP])
        self.joints[MIDDLE].setIndex(ID[MIDDLE])
        self.joints[BOTTOM].setIndex(ID[BOTTOM])
    
    def setParams(self,dirParams,fixedPointParams):
        self.joints[TOP].setParams(dirParams[TOP],fixedPointParams[TOP])
        self.joints[MIDDLE].setParams(dirParams[MIDDLE],fixedPointParams[MIDDLE])
        self.joints[BOTTOM].setParams(dirParams[BOTTOM],fixedPointParams[BOTTOM])
        self.doOnce = True
    
    def setKit(self,kit):
        for x in self.joints:
            x.setKit(kit)
            x.setPWM(500,2500)

    def setBumpPin(self,pin):
        self.bPin = pin
        gpio.setInput(pin)

    def setLegPos(self,x,y,z):
        t1,t2,t3,isPossible = ik.getInverse(x,y,z)

        if isPossible:
            # Store the Current Value of X,Y,Z
            if self.doOnce:
                self.doOnce=False
                self.x = x
                self.y = y
                self.z = z

            self.joints[TOP].writeAngle(t1)
            self.joints[MIDDLE].writeAngle(t2)
            self.joints[BOTTOM].writeAngle(t3)
            
        else:
            print("Inverse Not Possible")

    def updateBumpStatus(self):
        pass

    def StepInY(self,from_y,to_y):

        # input("Press Any Key:Leg Pickup")
        # Pickup the Leg
        self.setLegPos(self.x,from_y,self.Z_STEP_UP_HEIGHT)
        yield self.STEP_UP_DELAY


        # input("Press Any Key:Leg Rotate")
        # Rotate Top
        self.setLegPos(self.x,to_y,self.Z_STEP_UP_HEIGHT)
        yield self.STEP_UP_DELAY
        self.y = to_y 
        
        # input("Press Any Key:Leg Drop")
        # Drop Down the Leg
        self.setLegPos(self.x,to_y,self.z)
        yield self.STEP_UP_DELAY

    def StepInY_feedback(self,from_y,to_y):

        # input("Press Any Key:Leg Pickup")
        # Pickup the Leg
        self.setLegPos(self.x,from_y,self.Z_STEP_UP_HEIGHT)
        yield self.STEP_UP_DELAY


        # input("Press Any Key:Leg Rotate")
        # Rotate Top
        self.setLegPos(self.x,to_y,self.Z_STEP_UP_HEIGHT)
        yield self.STEP_UP_DELAY
        self.y = to_y 
        
        # Touch-down search (CREEP_DYN).  The foot is lowered from the lift height in small
        # steps until the IMU shows this leg's own corner of the body rising: the foot has met
        # the ground and started to carry weight.  The rise of a corner at (footX, footY) from
        # the body centre is  -footX*d(pitch) + footY*d(roll)  (pitch > 0 nose down, roll > 0
        # left side up; signs as SlopeLevel), so a body sagging towards the lifted leg, or tilt
        # from another leg settling, does not count as a touch-down.  The rise has to show on
        # touchDownConfirm checks in a row; the reference and each check are averages of
        # several IMU readings (noise).  The foot then stays touchDownPreload
        # below where the touch-down started, so it carries its share of the weight (the old
        # loop raised it until the 3-legged tilt came back, which left it just touching).
        lv = SlopeLevel()
        yield touchDownSettle           # let the body settle on the other 3 legs first
        def meanPR(n,spacing):
            # mean IMU pitch / roll over n readings, spacing s apart (the IMU updates at ~80 Hz)
            p = r = 0.0
            for i in range(n):
                if i:
                    yield spacing
                _, pi, ri = self.hw.imu_read()
                p += pi
                r += ri
            return p/n, r/n
        p0, r0 = yield from meanPR(touchDownBaselineReads,0.0125)  # reference: averaged, as one reading is noisy
        def cornerRise():
            # rise (cm) of this leg's corner since the reference, averaged over the readings taken
            # during one dropDownDelay
            p, r = yield from meanPR(touchDownReads,dropDownDelay/touchDownReads)
            dp = math.radians(lv.PITCH_SIGN*(p - p0))
            dr = math.radians(lv.ROLL_SIGN*(r - r0))
            return -self.footX*dp + self.footY*dr
        currentZ = self.Z_STEP_UP_HEIGHT
        touchZ = None
        confirm = 0
        rise = yield from cornerRise()
        while True:
            print("Corner rise:",rise," , currentZ:",currentZ)
            if rise <= touchDownStart:
                touchZ = None                               # (noise) not in contact yet
            elif touchZ is None:
                touchZ = currentZ + dropDownIncrements      # start of the rise that confirms contact
            if rise > touchDownRise:
                confirm += 1
                if confirm >= touchDownConfirm:
                    break
            else:
                confirm = 0
            if currentZ <= dropDownMax:     # bound: no ground found within reach, stop lowering
                break
            currentZ -= dropDownIncrements
            self.setLegPos(self.x,to_y,currentZ)
            rise = yield from cornerRise()  # takes dropDownDelay
        if touchZ is not None:
            currentZ = max(currentZ, touchZ - touchDownPreload)

        self.z=currentZ
        
        # input("Press Any Key:Leg Drop")
        # Drop Down the Leg
        self.setLegPos(self.x,to_y,self.z)
        # input("DropDown Complete")
        yield self.STEP_UP_DELAY

if __name__=="__main__":
    import IMU
    IMU.start()
    venom = Quadruped(servoId)
    venom.setParams(dirVector,FixedPoints)
    venom.go2CreepStartPosition()
    input("Press Enter")
    venom.walk(CREEP_DYN)

