#!/usr/bin/env python3
import argparse
import sys
import threading
import time
import serial


def reader_loop(ser: serial.Serial, stop_evt: threading.Event) -> None:
    while not stop_evt.is_set():
        try:
            line = ser.readline()
            if line:
                print(line.decode("utf-8", errors="replace").rstrip())
        except Exception as exc:
            if not stop_evt.is_set():
                print(f"[Serial read error] {exc}", file=sys.stderr)
            break


def main() -> None:
    parser = argparse.ArgumentParser(description="Safe STM32F407 TIM1 Steering Calibration & Test CLI")
    parser.add_argument("--port", default="/dev/ttyUSB0", help="Serial port (default: /dev/ttyUSB0)")
    parser.add_argument("--baud", type=int, default=115200, help="Baudrate (default: 115200)")
    args = parser.parse_args()

    ser = serial.Serial(args.port, args.baud, timeout=0.2)
    stop_evt = threading.Event()
    t = threading.Thread(target=reader_loop, args=(ser, stop_evt), daemon=True)
    t.start()

    time.sleep(0.2)
    ser.write(b"h\n")
    print("\nNhap lenh (vi du: z | mr | ml | p | L 12 200 | R 12 200 | D 23 14 | D 0 14 | i | s). Nhan Ctrl+C de thoat.")

    try:
        while True:
            cmd = input()
            ser.write((cmd.strip() + "\n").encode("utf-8"))
    except (KeyboardInterrupt, EOFError):
        try:
            ser.write(b"s\n")
            time.sleep(0.05)
        except Exception:
            pass
    finally:
        stop_evt.set()
        ser.close()


if __name__ == "__main__":
    main()
