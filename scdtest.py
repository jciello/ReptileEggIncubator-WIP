"""
scd40_test.py -- talks to the SCD40 directly, with none of the incubator code running.
Stop the incubator service first (so nothing else uses the I2C bus), then run:  python3 scd40_test.py
Leave it ~2 minutes and send the output. Ctrl+C to stop.
"""
import time

import board
import busio
import adafruit_scd4x

i2c = busio.I2C(board.SCL, board.SDA)

while not i2c.try_lock():
    pass
try:
    print("I2C devices on the main bus:", [hex(a) for a in i2c.scan()])
finally:
    i2c.unlock()

scd = adafruit_scd4x.SCD4X(i2c)
print("SCD40 serial number:", [hex(x) for x in scd.serial_number])
scd.start_periodic_measurement()
print("Periodic measurement started; the first sample should appear after ~5 s\n")

t0 = time.monotonic()
last_sample = None
try:
    while True:
        t = time.monotonic() - t0
        try:
            if scd.data_ready:
                co2 = scd.CO2
                gap = "" if last_sample is None else "  (%.1f s since previous sample)" % (t - last_sample)
                last_sample = t
                print("%6.1f s  CO2=%s ppm  T=%.1f C  RH=%.1f %%%s"
                      % (t, co2, scd.temperature, scd.relative_humidity, gap))
            else:
                print("%6.1f s  not ready" % t)
        except Exception as exc:
            print("%6.1f s  ERROR: %r" % (t, exc))
        time.sleep(2)
except KeyboardInterrupt:
    pass
finally:
    try:
        scd.stop_periodic_measurement()
    except Exception:
        pass
    i2c.deinit()
