"""On the robot:  python3 -m venom.robot   (dynamic creep, CREEP_DYN)"""
import logging
from .constants import servoId, dirVector, FixedPoints, CREEP_DYN
from .drivers import imu
from .quadruped import Quadruped

logging.basicConfig(level=logging.INFO)
imu.start()
venom = Quadruped(servoId)
venom.setParams(dirVector, FixedPoints)
venom.go2CreepStartPosition()
input("Press Enter")
venom.walk(CREEP_DYN)
