#!/usr/bin/env python3
"""Read the Airy's device info, diagnostics and key settings from its web interface.

Read-only: it only fetches the JSON the lidar's own web pages use.

  scripts/lidar_status.py                 one reading
  scripts/lidar_status.py --watch 15      temperature/power/rpm every 15 s until Ctrl-C
  scripts/lidar_status.py --ip 192.168.1.200
"""
import argparse, json, time, urllib.request

WARN_C = 85.0  # start of the device's own "85 ~ 100" running-hours band


def get(ip, name):
    with urllib.request.urlopen(f"http://{ip}/{name}", timeout=5) as r:
        return json.loads(r.read().decode("gb2312", "replace"))


def line(d):
    t = float(d["temp"])
    flag = "  <-- at or above %.0f C" % WARN_C if t >= WARN_C else ""
    return "%s  %.2f C  %s W  %s V  %s rpm%s" % (
        time.strftime("%H:%M:%S"), t, d["power"], d["volt"], d["rpm"], flag)


def main():
    ap = argparse.ArgumentParser(description=__doc__, formatter_class=argparse.RawDescriptionHelpFormatter)
    ap.add_argument("--ip", default="192.168.1.200")
    ap.add_argument("--watch", type=float, metavar="SECONDS", help="repeat the temperature line at this interval")
    a = ap.parse_args()

    if a.watch:
        try:
            while True:
                print(line(get(a.ip, "diag_data.json")), flush=True)
                time.sleep(a.watch)
        except KeyboardInterrupt:
            return

    dev, diag, cfg = (get(a.ip, n) for n in ("device_data.json", "diag_data.json", "setting_data.json"))
    print("Device     model %s, S/N %s, MAC %s, software %s" % (
        dev["lidar_model"], dev["sn"], dev["mac_addr"], dev["bot_soft_v"]))
    print("Now        " + line(diag))
    print("Laser      %s; time sync %s, %s" % (diag["laser_sts"], diag["sync_mode"], diag["sync_sts"]))
    print("Lifetime   %s total, %s start-ups" % (diag["total"], diag["startup_times"]))
    print("  hours by internal temperature:  <-40: %s | -40..-20: %s | -20..85: %s | 85..100: %s | >100: %s" % (
        diag["less_40"], diag["_40_to_20"], diag["_20_to_85"], diag["_85_to_100"], diag["greater_100"]))
    print("Network    lidar %s/%s -> destination %s; ports MSOP %s, DIFOP %s, IMU %s" % (
        cfg["SrcIp"], cfg["SrcMask"], cfg["DstIp"], cfg["MPort"], cfg["DPort"], cfg["IPort"]))
    print("Mode       %s, IMU %s" % (
        {"0": "Standby", "1": "High-Performance"}.get(cfg["OpM"], cfg["OpM"]),
        {"0": "off", "1": "on"}.get(cfg["ImuCtrl"], cfg["ImuCtrl"])))


if __name__ == "__main__":
    main()
