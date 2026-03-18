import datetime
import threading
from collections import deque

import matplotlib.pyplot as plt
import matplotlib.animation as animation
import serial
import struct


# ---------- configuration ----------
PORT_NAME = "COM3"
BAUDRATE = 921600
READ_TIMEOUT = 0.1  # seconds

PLOT_WINDOW_SECONDS = 20.0  # time window shown on the plot
MAX_POINTS = 2000  # maximum points stored in the rolling buffer


def parse_packet(packet: bytes):
    """Parse one packet from the MCU and return (ax, ay, az, gx, gy, gz, duty)."""
    values = list(struct.unpack("<6f", packet[:24]))
    for i, value in enumerate(values):
        values[i] = round(value, 3)

    TIM3_CCR1 = struct.unpack("<I", packet[24:28])[0]
    duty_cycle = 2.5 + 10 * (TIM3_CCR1 - 0x280) / (0x960 - 0x280)

    return (*values, duty_cycle)


class SerialReader(threading.Thread):
    def __init__(self, port_name, baudrate, timeout, buffer_size):
        super().__init__(daemon=True)
        self.port = serial.Serial(port_name, baudrate=baudrate, stopbits=1, parity=serial.PARITY_NONE, timeout=timeout)
        self.buffer = deque(maxlen=buffer_size)
        self.running = True

    def run(self):
        while self.running:
            packet = self.port.readline()  # 6 floats (24) + uint32 (4) + newline (1)
            if len(packet) < 29:
                continue

            try:
                entry = parse_packet(packet)
            except struct.error:
                continue

            timestamp = datetime.datetime.now().strftime("%Y-%m-%d %H:%M:%S.%f")[:-3]
            ax, ay, az, gx, gy, gz, duty = entry
            print(
                f"{timestamp} | "
                f"ax={ax:.3f}, ay={ay:.3f}, az={az:.3f}, "
                f"gx={gx:.3f}, gy={gy:.3f}, gz={gz:.3f}, "
                f"duty={duty:.3f}%"
            )

            self.buffer.append((datetime.datetime.now(), *entry))

    def stop(self):
        self.running = False
        self.port.close()


def main():
    reader = SerialReader(PORT_NAME, BAUDRATE, READ_TIMEOUT, MAX_POINTS)
    reader.start()

    fig, (ax1, ax2, ax3) = plt.subplots(3, 1, sharex=True, figsize=(10, 8))
    fig.suptitle("MPU6050 Live Data")

    lines = {
        "ax": ax1.plot([], [], label="ax")[0],
        "ay": ax1.plot([], [], label="ay")[0],
        "az": ax1.plot([], [], label="az")[0],
        "gx": ax2.plot([], [], label="gx")[0],
        "gy": ax2.plot([], [], label="gy")[0],
        "gz": ax2.plot([], [], label="gz")[0],
        "duty": ax3.plot([], [], label="duty", color="tab:orange")[0],
    }

    ax1.set_ylabel("Accel (g)")
    ax1.legend(loc="upper left")

    ax2.set_ylabel("Gyro (°/s)")
    ax2.legend(loc="upper left")

    ax3.set_ylabel("Duty (%)")
    ax3.set_xlabel("Time")
    ax3.legend(loc="upper left")

    def update(frame):
        if not reader.buffer:
            return lines.values()

        times, ax_vals, ay_vals, az_vals, gx_vals, gy_vals, gz_vals, duty_vals = zip(*reader.buffer)
        start_time = times[0]
        x = [(t - start_time).total_seconds() for t in times]

        lines["ax"].set_data(x, ax_vals)
        lines["ay"].set_data(x, ay_vals)
        lines["az"].set_data(x, az_vals)
        lines["gx"].set_data(x, gx_vals)
        lines["gy"].set_data(x, gy_vals)
        lines["gz"].set_data(x, gz_vals)
        lines["duty"].set_data(x, duty_vals)

        ax1.set_xlim(max(0.0, x[-1] - PLOT_WINDOW_SECONDS), x[-1] + 0.1)
        ax1.set_ylim(min(min(ax_vals), -2.0), max(max(ax_vals), 2.0))

        ax2.set_xlim(ax1.get_xlim())
        ax2.set_ylim(min(min(gx_vals + gy_vals + gz_vals), -200.0), max(max(gx_vals + gy_vals + gz_vals), 200.0))

        ax3.set_xlim(ax1.get_xlim())
        ax3.set_ylim(min(min(duty_vals), 0.0), max(max(duty_vals), 12.0))

        return lines.values()

    ani = animation.FuncAnimation(fig, update, interval=50, blit=False)

    try:
        plt.show()
    finally:
        reader.stop()


if __name__ == "__main__":
    main()
