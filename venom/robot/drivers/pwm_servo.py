"""PCA9685 servo interface: one pwmServo per joint, angles in IK degrees (see calibration.py)."""
import logging
from .. import calibration

log = logging.getLogger("venom.servo")


def init():
    # k.i2c_init()
    return True

def setPwmRange(index,lowerPWM,higherPWM,kit):
    kit.servo[index].set_pulse_width_range(lowerPWM,higherPWM)

def writeAngle(index,Angle,kit): #( _ , 0-180)
    # print("Writing Angle:",Angle," to Index:",index)
    kit.servo[index].angle=Angle   

# Servo Object 
class pwmServo:

    def __init__(self,index=None,dirVector=None,fixedPoint=None,kit=None):
        self.clamps = 0     # writes that had to be limited to the servo's travel
        self.last_angle = None   # the last IK angle (deg) it was told, before limiting
        if index!=None:
            self.setIndex(index)
        if dirVector!=None:
            self.dirVector = dirVector
        if fixedPoint!=None:
            self.fixedPoint=fixedPoint
        if kit!=None:
            self.kit=kit
        

    def setIndex(self,index):
        self.index = index

    def setPWM(self,minPWM,maxPWM):
        setPwmRange(self.index,minPWM,maxPWM,self.kit)

    def setParams(self,dirVector,fixedPoint):
        self.dirVector=dirVector
        self.fixedPoint=fixedPoint

    def setKit(self,kit):
        self.kit = kit

    def writeRawAngle(self,Angle): #( _ , 0-1023)
        return writeAngle(self.index,Angle,self.kit)


    def writeAngle(self,Angle):
        self.last_angle = Angle
        RawAngle, clamped = calibration.clamp_raw(calibration.ik_to_raw(Angle, self.dirVector, self.fixedPoint))
        if clamped:
            self.clamps += 1
            log.warning("Angle limit reached on servo %s", self.index)
        return writeAngle(self.index,RawAngle,self.kit)


if __name__=="__main__":
    pass

