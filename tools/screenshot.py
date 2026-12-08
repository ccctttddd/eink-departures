#!/usr/bin/env python3
# Usage: screenshot.py OUT.png
# Asks the board over USB for what its screen shows and saves it as an image.
import glob, os, re, struct, sys, termios, time, zlib

ports = glob.glob("/dev/cu.usbmodem*")
if not ports:
    sys.exit("no port")
fd = os.open(ports[0], os.O_RDWR | os.O_NOCTTY | os.O_NONBLOCK)
a = termios.tcgetattr(fd)
a[0] = 0; a[1] = 0; a[3] = 0
a[2] = termios.CS8 | termios.CREAD | termios.CLOCAL
a[4] = a[5] = termios.B115200
termios.tcsetattr(fd, termios.TCSANOW, a)
os.write(fd, b"shot\n")

buf, end = b"", time.time() + 40          # the board may be busy fetching for a few seconds
while time.time() < end and b"[shot] end" not in buf:
    try:
        buf += os.read(fd, 65536)
    except BlockingIOError:
        time.sleep(0.01)
os.close(fd)

text = buf.decode(errors="replace")
body = text[text.find("[shot] begin"):text.find("[shot] end")]
rows = [bytes.fromhex(l) for l in body.split() if re.fullmatch(r"[0-9a-f]{200}", l)]
if len(rows) != 480:
    sys.exit(f"incomplete screenshot: {len(rows)} of 480 rows")

def chunk(kind, data):
    return struct.pack(">I", len(data)) + kind + data + struct.pack(">I", zlib.crc32(kind + data))

with open(sys.argv[1], "wb") as f:
    f.write(b"\x89PNG\r\n\x1a\n" + chunk(b"IHDR", struct.pack(">IIBBBBB", 800, 480, 1, 0, 0, 0, 0)) +
            chunk(b"IDAT", zlib.compress(b"".join(b"\0" + r for r in rows))) + chunk(b"IEND", b""))
print("saved", sys.argv[1])
