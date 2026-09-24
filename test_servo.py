import logging
import time
from control import Control

logging.basicConfig(level=logging.INFO)

# Create Control instance (uses default GPIO19 and GPIO20)
ctrl = Control()

try:
    print("--- Starting Servo Test ---")

    print("1. Opening Vents (Target: 90 degrees)...")
    ctrl.open_vents()
    time.sleep(3)

    print("2. Closing Vents (Target: 10 degrees)...")
    ctrl.close_vents()
    time.sleep(3)

    print("3. Toggling open once more...")
    ctrl.open_vents()
    time.sleep(2)

    print("--- Servo Test Complete ---")

finally:
    ctrl.cleanup()