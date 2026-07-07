import time
#import max30105  # Fixed import

# Initialize the lowercase class name from the module
sensor = max30105.MAX30105()

# Initialize sensor with default settings
if sensor.setup():
    print("Sensor initialized successfully!")
else:
    print("Sensor not found. Check wiring.")
    exit()

# Start reading particles/red/ir values
print("Starting readings... Press Ctrl+C to stop.")
try:
    while True:
        # Get raw data values
        r, ir, g = sensor.get_data()
        print(f"Red: {r}, IR: {ir}, Green: {g}")
        time.sleep(1)
except KeyboardInterrupt:
    print("\nStopping sensor readings.")