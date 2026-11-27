#!/usr/bin/env python3
"""Save one point cloud frame as a picture (and optionally as a .npy array).

For looking at the data without a display. The picture has a top-down view coloured by
height, a range image and an intensity image. Run `source scripts/env.sh` first, with
the driver running.

  scripts/snapshot.py                          -> airy_frame.png in the current folder
  scripts/snapshot.py out.png --npy out.npy    also keep the raw points
  scripts/snapshot.py out.png --from-npy out.npy   re-render a saved frame (no ROS needed)

Drawn with Pillow because the system matplotlib does not load with the installed numpy.
"""
import argparse, sys, time
import numpy as np

_NP_TYPES = {1: "i1", 2: "u1", 3: "<i2", 4: "<u2", 5: "<i4", 6: "<u4", 7: "<f4", 8: "<f8"}
_STOPS = np.array([[48, 18, 59], [70, 134, 251], [27, 229, 181], [164, 252, 60],
                   [251, 185, 56], [227, 68, 10], [122, 4, 3]], float)


def cloud_to_array(msg):
    """PointCloud2 -> structured array shaped (height, width), using the message's own field layout."""
    dt = np.dtype({"names": [f.name for f in msg.fields],
                   "formats": [_NP_TYPES[f.datatype] for f in msg.fields],
                   "offsets": [f.offset for f in msg.fields],
                   "itemsize": msg.point_step})
    return np.frombuffer(bytes(msg.data), dtype=dt).reshape(msg.height, msg.width)


def grab_frame(topic, timeout):
    import rclpy
    from rclpy.node import Node
    from rclpy.qos import QoSProfile
    from sensor_msgs.msg import PointCloud2
    rclpy.init()
    node = Node("airy_snapshot")
    got = []
    node.create_subscription(PointCloud2, topic, got.append, QoSProfile(depth=5))
    t0 = time.time()
    while not got and time.time() - t0 < timeout:
        rclpy.spin_once(node, timeout_sec=0.1)
    if not got:
        raise SystemExit("No point cloud on %s in %.0f s. Is the driver running, and is ROS_LOCALHOST_ONLY "
                         "the same here as in the driver's terminal?" % (topic, timeout))
    return cloud_to_array(got[0])


def _colour(v):
    v = np.clip(v, 0, 1)
    p = v * (len(_STOPS) - 1)
    i = np.clip(p.astype(int), 0, len(_STOPS) - 2)
    f = (p - i)[..., None]
    return (_STOPS[i] * (1 - f) + _STOPS[i + 1] * f).astype(np.uint8)


def render(cloud, out, width=900):
    from PIL import Image, ImageDraw
    x, y, z, inten = cloud["x"], cloud["y"], cloud["z"], cloud["intensity"]
    ok = np.isfinite(x)
    if not ok.any():
        raise SystemExit("The frame has no valid points.")
    rng = np.sqrt(x ** 2 + y ** 2 + z ** 2)

    # Top-down view, drawn low-to-high so the highest points end up on top.
    W = width
    ext = max(np.abs(x[ok]).max(), np.abs(y[ok]).max()) * 1.05
    sc = W / 2 / ext
    top = np.full((W, W, 3), 18, np.uint8)
    px = (W / 2 + x[ok] * sc).astype(int)
    py = (W / 2 - y[ok] * sc).astype(int)
    zz = z[ok]
    col = _colour((zz - zz.min()) / (np.ptp(zz) + 1e-9))
    order = np.argsort(zz)
    for dx in (0, 1):
        for dy in (0, 1):
            top[np.clip(py[order] + dy, 0, W - 1), np.clip(px[order] + dx, 0, W - 1)] = col[order]
    im = Image.fromarray(top)
    d = ImageDraw.Draw(im)
    step = max(1, int(round(ext / 5)))
    for rm in range(step, int(ext) + 1, step):
        d.ellipse([W / 2 - rm * sc, W / 2 - rm * sc, W / 2 + rm * sc, W / 2 + rm * sc], outline=(70, 70, 70))
        d.text((W / 2 + rm * sc + 3, W / 2 + 2), "%d m" % rm, fill=(150, 150, 150))
    d.line([W / 2 - 6, W / 2, W / 2 + 6, W / 2], fill=(255, 255, 255))
    d.line([W / 2, W / 2 - 6, W / 2, W / 2 + 6], fill=(255, 255, 255))
    d.text((8, 8), "Top-down view (x right, y up), colour = height z (%.2f to %.2f m)" % (zz.min(), zz.max()),
           fill=(230, 230, 230))

    # Range and intensity images: one row per channel, one column per azimuth step.
    rows, cols = ok.T.shape
    strip_h = rows * max(1, 288 // rows)

    def strip(values, scale):
        img = _colour(np.where(ok, values, 0).T / scale)
        img[~ok.T] = 0
        return Image.fromarray(img).resize((W, strip_h), Image.NEAREST)

    r98 = np.percentile(rng[ok], 98)
    i98 = max(1.0, np.percentile(inten[ok], 98))
    canvas = Image.new("RGB", (W, W + 2 * (strip_h + 22)), (18, 18, 18))
    canvas.paste(im, (0, 0))
    dd = ImageDraw.Draw(canvas)
    yo = W
    dd.text((8, yo + 5), "Range image (%d channels x %d azimuth steps), colour = distance up to %.1f m" % (
        rows, cols, r98), fill=(230, 230, 230))
    canvas.paste(strip(rng, r98), (0, yo + 22))
    yo += 22 + strip_h
    dd.text((8, yo + 5), "Intensity image, colour = intensity up to %d" % i98, fill=(230, 230, 230))
    canvas.paste(strip(inten, i98), (0, yo + 22))
    canvas.save(out)
    return ok, rng


def main():
    ap = argparse.ArgumentParser(description=__doc__, formatter_class=argparse.RawDescriptionHelpFormatter)
    ap.add_argument("out", nargs="?", default="airy_frame.png")
    ap.add_argument("--topic", default="/rslidar_points")
    ap.add_argument("--timeout", type=float, default=10.0)
    ap.add_argument("--npy", help="also save the raw frame here")
    ap.add_argument("--from-npy", help="render this saved frame instead of grabbing a live one")
    a = ap.parse_args()

    cloud = np.load(a.from_npy) if a.from_npy else grab_frame(a.topic, a.timeout)
    if a.npy:
        np.save(a.npy, cloud)
    ok, rng = render(cloud, a.out)
    print("%s: %d x %d points, %d valid (%.0f%%), range %.2f to %.2f m" % (
        a.out, cloud.shape[0], cloud.shape[1], ok.sum(), 100 * ok.mean(), rng[ok].min(), rng[ok].max()))


if __name__ == "__main__":
    main()
