import sys, os
_HERE = os.path.dirname(os.path.abspath(__file__))
sys.path.insert(0, os.path.join(_HERE, "..", "Core"))
sys.path.insert(0, os.path.join(_HERE, ".."))
import pwmServo as sServo
import constants as k
k.initHardware()

if __name__ == '__main__':
    # Open port
    print("Opening Port!")
    if sServo.init():
    	#take Id for the Servos as Input

        servoList=[]
        for i in range(0,12):
            servo=None
            if i<3:
                servo = sServo.pwmServo(index=k.servoId[i],dirVector=k.dirVector[i],fixedPoint=k.FixedPoints[i],kit=k.kit2)
                servo.setKit(k.kit2)
            elif i<6:
                servo = sServo.pwmServo(index=k.servoId[i],dirVector=k.dirVector[i],fixedPoint=k.FixedPoints[i],kit=k.kit1)
                servo.setKit(k.kit2)
            elif i<9:
                servo = sServo.pwmServo(index=k.servoId[i],dirVector=k.dirVector[i],fixedPoint=k.FixedPoints[i],kit=k.kit1)
                servo.setKit(k.kit1)
            else:
                servo = sServo.pwmServo(index=k.servoId[i],dirVector=k.dirVector[i],fixedPoint=k.FixedPoints[i],kit=k.kit1)
                servo.setKit(k.kit1)
                
            servo.setPWM(500,2500)
            servoList.append(servo)
            
        Tangle = 0
        for i in range(0,12):
            servoList[i].writeAngle(Tangle)

