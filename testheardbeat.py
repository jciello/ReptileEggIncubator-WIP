import time
from smbus2 import SMBus

# MAX30105 I2C standard address
I2C_ADDRESS = 0x57

# Basic Registers
REG_INTR_ENABLE_1 = 0x02
REG_MODE_CONFIG = 0x09
REG_SPO2_CONFIG = 0x0A
REG_LED1_PA = 0x0C # Red LED amplitude
REG_LED2_PA = 0x0D # IR LED amplitude
REG_FIFO_DATA = 0x07

def setup_sensor(bus):
    # Reset the sensor
    bus.write_byte_data(I2C_ADDRESS, REG_MODE_CONFIG, 0x40)
    time.sleep(0.1)
    
    # Mode Config: SpO2 mode (Red + IR active)
    bus.write_byte_data(I2C_ADDRESS, REG_MODE_CONFIG, 0x03)
    
    # SpO2 Config: 411us pulse width, 100 samples/sec, 18-bit ADC resolution
    bus.write_byte_data(I2C_ADDRESS, REG_SPO2_CONFIG, 0x27)
    
    # Set LED Pulse Amplitudes (brightness control)
    bus.write_byte_data(I2C_ADDRESS, REG_LED1_PA, 0x24) # Turn on Red LED
    bus.write_byte_data(I2C_ADDRESS, REG_LED2_PA, 0x24) # Turn on IR LED

def read_fifo(bus):
    # Read raw 3-byte data blocks from FIFO
    # This reads a basic chunk to verify data registers update
    data = bus.read_i2c_block_data(I2C_ADDRESS, REG_FIFO_DATA, 6)
    red_led = (data[0] << 16 | data[1] << 8 | data[2]) & 0x3FFFF
    ir_led = (data[3] << 16 | data[4] << 8 | data[5]) & 0x3FFFF
    return red_led, ir_led

def main():
    print("Initializing MAX30105 testing script...")
    with SMBus(1) as bus:
        setup_sensor(bus)
        print("Sensor initialized. Place your finger on the glass element.")
        print("Press Ctrl+C to exit.\n")
        
        while True:
            try:
                red, ir = read_fifo(bus)
                print(f"Raw Red LED: {red:<8} | Raw IR LED: {ir:<8}")
                time.sleep(0.2)
            except Exception as e:
                # If FIFO is empty momentarily, pass
                time.sleep(0.1)

if __name__ == "__main__":
    try:
        main()
    except KeyboardInterrupt:
        print("\nTesting stopped.")