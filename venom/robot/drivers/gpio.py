from ..constants import BUMPA, BUMPB, BUMPC, BUMPD

GPIO = None

def _gpio():
    """RPi.GPIO, imported on first use (so importing this module needs no hardware)."""
    global GPIO
    if GPIO is None:
        import RPi.GPIO
        GPIO = RPi.GPIO
    return GPIO



def setInput(pin):
    _gpio()
    try:
        GPIO.setup(pin, GPIO.IN)  # set pin as an input pin
    except:
        GPIO.cleanup()
        GPIO.setmode(GPIO.BCM)  # BCM pin-numbering scheme from Raspberry Pi
        GPIO.setup(pin, GPIO.IN)  # set pin as an input pin


def readInput(pin):
    _gpio()
    value = GPIO.input(pin)
    if value == GPIO.HIGH:
        return False
    else:
        return True


if __name__=="__main__":
    setInput(BUMPA)
    setInput(BUMPB)
    setInput(BUMPC)
    setInput(BUMPD)


    while True:
        print(readInput(BUMPA),readInput(BUMPB),readInput(BUMPC),readInput(BUMPD))
        # time.sleep(0.1)



