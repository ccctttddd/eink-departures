#!/usr/bin/env python3
# Usage: serial_cmd.py SECONDS "cmd1" ["cmd2" ...]
# Sends each command (newline-terminated) to /dev/cu.usbmodem*, then prints output for SECONDS.
import glob, os, sys, termios, time

secs = float(sys.argv[1])
ports = glob.glob("/dev/cu.usbmodem*")
if not ports:
    sys.exit("no port")
fd = os.open(ports[0], os.O_RDWR | os.O_NOCTTY | os.O_NONBLOCK)
a = termios.tcgetattr(fd)
a[0] = 0; a[1] = 0; a[3] = 0
a[2] = termios.CS8 | termios.CREAD | termios.CLOCAL
a[4] = a[5] = termios.B115200
termios.tcsetattr(fd, termios.TCSANOW, a)
time.sleep(0.3)
for c in sys.argv[2:]:
    os.write(fd, (c + "\n").encode())
    time.sleep(0.5)
end = time.time() + secs
buf = b""
while time.time() < end:
    try:
        d = os.read(fd, 4096)
    except BlockingIOError:
        time.sleep(0.05); continue
    except OSError:
        break
    buf += d
    while b"\n" in buf:
        line, buf = buf.split(b"\n", 1)
        print(f"[{time.strftime('%H:%M:%S')}] {line.decode(errors='replace').rstrip()}", flush=True)
os.close(fd)
