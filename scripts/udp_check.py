#!/usr/bin/env python3
"""Check that the lidar's raw UDP packets reach this machine (no ROS needed).

Run this with the driver STOPPED: the ports can only be held by one program, and this
script refuses to start on a port that is already in use.

Expected at 600 rpm: MSOP about 2250 pkt/s, DIFOP about 1 pkt/s, IMU 200 pkt/s.
If nothing arrives but ping works, the lidar's destination IP is probably not one of
this machine's addresses (see scripts/lidar_status.py).
"""
import argparse, socket, time

ap = argparse.ArgumentParser(description=__doc__, formatter_class=argparse.RawDescriptionHelpFormatter)
ap.add_argument("--seconds", type=float, default=2.0)
ap.add_argument("--ports", default="6699:MSOP,7788:DIFOP,6688:IMU")
a = ap.parse_args()

for item in a.ports.split(","):
    port, name = item.split(":")
    s = socket.socket(socket.AF_INET, socket.SOCK_DGRAM)
    try:
        s.bind(("", int(port)))
    except OSError as e:
        print("%-5s port %s: cannot listen (%s) - is the driver running?" % (name, port, e.strerror))
        continue
    s.settimeout(0.5)
    n = nbytes = 0
    src = size = None
    t0 = time.time()
    while time.time() - t0 < a.seconds:
        try:
            d, addr = s.recvfrom(65535)
        except socket.timeout:
            continue
        n += 1; nbytes += len(d); src, size = addr[0], len(d)
    dt = time.time() - t0
    if n:
        print("%-5s port %s: %.0f pkt/s, %.2f Mbit/s, %d-byte packets from %s" % (
            name, port, n / dt, nbytes * 8 / dt / 1e6, size, src))
    else:
        print("%-5s port %s: nothing received in %.0f s" % (name, port, dt))
    s.close()
