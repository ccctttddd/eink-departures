#!/usr/bin/env python3
# Usage: serial_log.py SECONDS [STOP_REGEX]
# Reads /dev/cu.usbmodem* at 115200, reconnecting when the port vanishes (deep sleep).
# Stops after SECONDS, or once STOP_REGEX has matched a line.
import glob, os, re, sys, termios, time

limit = float(sys.argv[1])
stop = re.compile(sys.argv[2]) if len(sys.argv) > 2 else None
end = time.time() + limit
buf = b""

def open_port():
    ports = glob.glob("/dev/cu.usbmodem*")
    if not ports:
        return None
    try:
        fd = os.open(ports[0], os.O_RDONLY | os.O_NOCTTY | os.O_NONBLOCK)
        a = termios.tcgetattr(fd)
        a[0] = 0; a[1] = 0; a[3] = 0
        a[2] = termios.CS8 | termios.CREAD | termios.CLOCAL
        a[4] = a[5] = termios.B115200
        termios.tcsetattr(fd, termios.TCSANOW, a)
        print(f"--- [{time.strftime('%H:%M:%S')}] port {ports[0]} open", flush=True)
        return fd
    except OSError:
        return None

fd = None
while time.time() < end:
    if fd is None:
        fd = open_port()
        if fd is None:
            time.sleep(0.05)
            continue
    try:
        data = os.read(fd, 4096)
    except BlockingIOError:
        time.sleep(0.02); continue
    except OSError:
        data = b""
    if not data:
        if not glob.glob("/dev/cu.usbmodem*"):
            os.close(fd); fd = None
            print(f"--- [{time.strftime('%H:%M:%S')}] port gone (sleeping)", flush=True)
        else:
            time.sleep(0.02)
        continue
    buf += data
    while b"\n" in buf:
        line, buf = buf.split(b"\n", 1)
        text = line.decode(errors="replace").rstrip("\r")
        print(f"[{time.strftime('%H:%M:%S')}] {text}", flush=True)
        if stop and stop.search(text):
            sys.exit(0)
print("--- time limit reached", flush=True)
