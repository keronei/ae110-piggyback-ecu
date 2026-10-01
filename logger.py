#!/usr/bin/env python3

import serial
import serial.tools.list_ports
from datetime import datetime
from pathlib import Path
import sys

# =========================
# Configuration
# =========================

BAUD_RATE = 9600

# Leave as None to automatically find the Arduino.
# Or set it explicitly, e.g.:
# SERIAL_PORT = "/dev/cu.usbmodem14101"
SERIAL_PORT = None

LOG_DIRECTORY = Path("logs")


# =========================
# Find Arduino serial port
# =========================

def find_serial_port():
    ports = list(serial.tools.list_ports.comports())

    if not ports:
        print("No serial ports found.")
        sys.exit(1)

    # Try to identify an Arduino-like device automatically
    for port in ports:
        description = (port.description or "").lower()
        manufacturer = (port.manufacturer or "").lower()

        if any(x in description or x in manufacturer for x in [
            "arduino",
            "usb serial",
            "wch",
            "ch340",
            "ch341",
            "usbmodem",
            "usbserial",
        ]):
            return port.device

    # If we couldn't identify it, show available ports
    print("Could not automatically identify the Arduino.")
    print("\nAvailable serial ports:")

    for i, port in enumerate(ports):
        print(f"  [{i}] {port.device} - {port.description}")

    try:
        choice = int(input("\nSelect the port number: "))
        return ports[choice].device
    except (ValueError, IndexError):
        print("Invalid selection.")
        sys.exit(1)


# =========================
# Main
# =========================

def main():

    # Select serial port
    port = SERIAL_PORT if SERIAL_PORT else find_serial_port()

    # Create logs directory
    LOG_DIRECTORY.mkdir(exist_ok=True)

    # Create unique filename
    start_time = datetime.now()
    filename = start_time.strftime("arduino_%Y-%m-%d_%H-%M-%S.log")
    log_file = LOG_DIRECTORY / filename

    print(f"Serial port : {port}")
    print(f"Baud rate   : {BAUD_RATE}")
    print(f"Log file    : {log_file}")
    print()
    print("Collecting Arduino serial output...")
    print("Press Ctrl+C to stop.\n")

    try:
        with serial.Serial(
            port=port,
            baudrate=BAUD_RATE,
            timeout=1
        ) as ser:

            # Some Arduinos reset when the serial port is opened.
            # Give it a moment to boot.
            import time
            time.sleep(2)

            with open(log_file, "a", buffering=1) as f:

                while True:
                    line = ser.readline()

                    if not line:
                        continue

                    # Decode Arduino output safely
                    text = line.decode(
                        "utf-8",
                        errors="replace"
                    ).rstrip("\r\n")

                    timestamp = datetime.now().strftime(
                        "%Y-%m-%d %H:%M:%S.%f"
                    )[:-3]

                    output = f"[{timestamp}] {text}"

                    # Display on terminal
                    print(output)

                    # Save to file
                    f.write(output + "\n")

    except KeyboardInterrupt:
        print("\n\nLogging stopped.")
        print(f"Log saved to: {log_file}")

    except serial.SerialException as e:
        print(f"\nSerial error: {e}")
        sys.exit(1)


if __name__ == "__main__":
    main()