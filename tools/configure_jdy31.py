"""Set a disconnected JDY-31's TTL UART to the PHC logger speed via USB-TTL."""
import argparse
import re
import sys
import time

import serial

TARGET = 115200


def ask(port, command):
    port.reset_input_buffer()
    port.write(command + b"\r\n")
    port.flush()
    return port.read(128)


def identify(port, rate):
    port.baudrate = rate
    answer = ask(port, b"AT+VERSION")
    return re.search(rb"\+VERSION\s*=\s*JDY-31\b", answer, re.I) is not None


def configure(port):
    for rate in (TARGET, 9600, 19200, 38400, 57600, 128000):
        if identify(port, rate):
            break
    else:
        raise ValueError("No JDY-31 version response. No settings written. Check USB-TTL port, RX/TX, power and disconnect Bluetooth.")
    if rate != TARGET:
        ask(port, b"AT+BAUD8")  # ACK may already be at the new speed.
        time.sleep(0.25)
        if not identify(port, TARGET):
            raise ValueError("115200 not verified. Power-cycle the module alone and rerun.")
    print("OK: JDY-31 responds at 115200 8N1. Disconnect USB-TTL before connecting the car.")


def main():
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument("port", help="physical USB-TTL COM port, NOT Bluetooth COM")
    args = parser.parse_args()
    try:
        with serial.Serial(args.port, TARGET, timeout=0.45, write_timeout=1) as port:
            configure(port)
    except (serial.SerialException, ValueError, OSError) as exc:
        print(exc, file=sys.stderr)
        return 1
    return 0


if __name__ == "__main__":
    sys.exit(main())
