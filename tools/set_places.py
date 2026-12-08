#!/usr/bin/env python3
# Restores a board's private settings over USB: where home and the two route destinations are, and
# the heartbeat address. They live in a file outside the repository; the board keeps its own copy.
# Usage: set_places.py [FILE]   (default ~/.config/eink-departures/places.json)
#   {"home": "<address>", "places": [{"label": "<shown on screen>", "address": "<address>"}, ...],
#    "heartbeat": "<https://hc-ping.com/...>",
#    "walk": {"ubahn": MIN, "bus": MIN, "harras": MIN}, "morning": [FROM_HOUR, TO_HOUR]}
# A place may add "exit": {"stop": "<stop name>", "mins": MIN}, your own walk from where you get off.
# Everything but home and places is optional.
# Addresses are looked up with MVV's journey planner.
import glob, json, os, sys, termios, time, urllib.parse, urllib.request

path = sys.argv[1] if len(sys.argv) > 1 else os.path.expanduser("~/.config/eink-departures/places.json")
config = json.load(open(path))

def locate(address):
    query = urllib.parse.urlencode({"outputFormat": "rapidJSON", "type_sf": "any", "name_sf": address,
                                    "coordOutputFormat": "WGS84[DD.ddddd]"})
    request = urllib.request.Request("https://efa.mvv-muenchen.de/ng/XML_STOPFINDER_REQUEST?" + query,
                                     headers={"User-Agent": "departure-board-setup/1.0"})
    found = json.load(urllib.request.urlopen(request, timeout=30)).get("locations", [])
    if not found:
        sys.exit(f"not found: {address}")
    # an exact house number beats a similarly named stop
    best = max(found, key=lambda l: (l.get("type") == "singlehouse", l.get("matchQuality", 0)))
    print(f"  {address}  ->  {best['name']}")
    return "%.6f,%.6f" % tuple(best["coord"])

commands = [("home " + locate(config["home"]), "home saved")]
for number, place in enumerate(config["places"][:2], 1):
    commands.append((f"place {number} {locate(place['address'])} {place['label']}", f"place {number} saved"))
    if place.get("exit"):
        commands.append((f"exit {number} {place['exit']['mins']} {place['exit']['stop']}", f"exit {number} saved"))
if config.get("walk"):
    walk = config["walk"]
    commands.append((f"walk {walk['ubahn']} {walk['bus']} {walk['harras']}", "walk saved"))
if config.get("morning"):
    commands.append(("morning %d %d" % tuple(config["morning"]), "morning saved"))

if config.get("heartbeat"):
    commands.append(("heartbeat " + config["heartbeat"], "heartbeat = "))

ports = glob.glob("/dev/cu.usbmodem*")
if not ports:
    sys.exit("no board found on USB")
fd = os.open(ports[0], os.O_RDWR | os.O_NOCTTY | os.O_NONBLOCK)
a = termios.tcgetattr(fd)
a[0] = 0; a[1] = 0; a[3] = 0
a[2] = termios.CS8 | termios.CREAD | termios.CLOCAL
a[4] = a[5] = termios.B115200
termios.tcsetattr(fd, termios.TCSANOW, a)
time.sleep(0.3)
for command, reply in commands:               # one at a time: the board may be busy fetching
    os.write(fd, (command + "\n").encode())
    seen, end = b"", time.time() + 30
    while reply.encode() not in seen:
        if time.time() > end:
            sys.exit(f"no reply from the board ({reply})")
        try:
            seen += os.read(fd, 4096)
        except BlockingIOError:
            time.sleep(0.05)
    print("board:", reply.rstrip(" =") + (" saved" if reply.endswith("= ") else ""))
os.close(fd)
