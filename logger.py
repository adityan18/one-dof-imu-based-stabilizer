import datetime
import serial
import struct

port = serial.Serial("COM3", baudrate=921600, stopbits=1, parity=serial.PARITY_NONE)

while True:
    data = port.readline()  # read exactly 24 bytes
    # print(data, len(data))
    # try:
    if(len(data) < 28):
        continue
    values = list(struct.unpack('<6f', data[:24]))  # Remove the newline character
    for i, value in enumerate(values):
            values[i] = round(value, 3)
    timestamp = datetime.datetime.now().strftime('%Y-%m-%d %H:%M:%S.%f')[:-3]

    TIM3_CCR1 = struct.unpack('<I', data[24:28])[0]
    duty_cycle = 2.5 + 10 * (TIM3_CCR1 - 0x280) / (0x960 - 0x280)

    # Print a compact, human-readable summary
    print(
        f"{timestamp} | "
        f"ax={values[0]:.3f}, ay={values[1]:.3f}, az={values[2]:.3f}, "
        f"gx={values[3]:.3f}, gy={values[4]:.3f}, gz={values[5]:.3f}, "
        f"duty={duty_cycle:.3f}%"
    )
