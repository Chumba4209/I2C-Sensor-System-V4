"""
pipeline_display.py


Reads eCO2 from Slave 1 (SGP30, 0x10) and CO2 from Slave 2 (PAS CO2, 0x11),
then pushes a combined 6-byte packet to Slave 3 (CYD display, 0x12) every 2s.

Also monitors which cloud pipelines are actively running and sets the
db_status byte accordingly.

Packet format (6 bytes):
    [eCO2_H] [eCO2_L] [CO2_H] [CO2_L] [db_status] [checksum]

db_status bits:
    bit 0 = ThingSpeak active
    bit 1 = AdafruitIO active
    bit 2 = MongoDB Atlas active

Checksum = XOR of first 5 bytes.

Usage:
    python3 ~/pipeline_display.py

Run alongside your other pipeline scripts in separate SSH sessions.
"""

import smbus2
import time
import subprocess

# 
#  I2C addresses 
SLAVE1_ADDR  = 0x10   # SGP30
SLAVE2_ADDR  = 0x11   # PAS CO2
DISPLAY_ADDR = 0x12   # CYD display

# 
#  Read eCO2 from Slave 1 
def read_eco2():
    try:
        bus   = smbus2.SMBus(1)
        write = smbus2.i2c_msg.write(SLAVE1_ADDR, [0x01])
        read  = smbus2.i2c_msg.read(SLAVE1_ADDR, 2)
        bus.i2c_rdwr(write, read)
        data  = list(read)
        bus.close()
        return (data[0] << 8) | data[1]
    except Exception as e:
        print(f"[I2C] Slave 1 read error: {e}")
        return 0

# 
#  Read CO2 from Slave 2 

def read_co2():
    try:
        bus   = smbus2.SMBus(1)
        write = smbus2.i2c_msg.write(SLAVE2_ADDR, [0x01])
        read  = smbus2.i2c_msg.read(SLAVE2_ADDR, 2)
        bus.i2c_rdwr(write, read)
        data  = list(read)
        bus.close()
        return (data[0] << 8) | data[1]
    except Exception as e:
        print(f"[I2C] Slave 2 read error: {e}")
        return 0

# 
#  Check which pipelines are running 

def get_db_status():
    """
    Checks running Python processes to see which cloud pipelines are active.
    Returns a status byte: bit0=ThingSpeak, bit1=AdafruitIO, bit2=MongoDB
    """
    try:
        result = subprocess.run(['ps', 'aux'], capture_output=True, text=True)
        procs  = result.stdout
        ts_on  = 'pipeline_thingspeak'  in procs or 'pipeline_pasco2_thingspeak'  in procs
        aio_on = 'pipeline_adafruit'    in procs or 'pipeline_pasco2_adafruit'    in procs
        mg_on  = 'pipeline_mongo'       in procs or 'pipeline_pasco2_mongo'       in procs
        status = 0
        if ts_on:  status |= 0x01
        if aio_on: status |= 0x02
        if mg_on:  status |= 0x04
        return status
    except Exception:
        return 0

# 
#  Send packet to CYD (Slave 3) 
# ─
def send_to_display(eco2, co2, db_status):
    try:
        eco2_h = (eco2 >> 8) & 0xFF
        eco2_l =  eco2       & 0xFF
        co2_h  = (co2  >> 8) & 0xFF
        co2_l  =  co2        & 0xFF
        chk    = eco2_h ^ eco2_l ^ co2_h ^ co2_l ^ db_status

        packet = [eco2_h, eco2_l, co2_h, co2_l, db_status, chk]

        bus = smbus2.SMBus(1)
        bus.write_i2c_block_data(DISPLAY_ADDR, 0x00, packet)
        bus.close()
        print(f"[CYD] Sent → eCO2={eco2} ppm | CO2={co2} ppm | DB=0x{db_status:02X}")
    except Exception as e:
        print(f"[CYD] Send error: {e}")

# 
#  Main loop 

print("Display pipeline running — pushing to CYD (Slave 3) every 2 seconds...")
print(f"Slave 1: 0x{SLAVE1_ADDR:02X} | Slave 2: 0x{SLAVE2_ADDR:02X} | CYD: 0x{DISPLAY_ADDR:02X}")
print("Press Ctrl+C to stop.\n")

while True:
    eco2      = read_eco2()
    co2       = read_co2()
    db_status = get_db_status()
    send_to_display(eco2, co2, db_status)
    time.sleep(2)
