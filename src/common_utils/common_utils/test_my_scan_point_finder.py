#!/usr/bin/env python3
import json
import matplotlib.pyplot as plt

from geo_utils import (
    gnss_to_ned,
    generate_scan_rectangles_lla,
    ned_to_gnss,
    )

#!/usr/bin/env python3
import json
import matplotlib.pyplot as plt

def plot_scan_rectangles(rectangle_lla, scan_rects):
    ref_lat, ref_lon = rectangle_lla[0]
    ref_alt = 0.0

    def to_xy(lat, lon):
        n, e, _ = gnss_to_ned(ref_lat, ref_lon, ref_alt, lat, lon, ref_alt)
        return e, n  # plot E vs N

    # plot outer rectangle
    outer = rectangle_lla + [rectangle_lla[0]]
    ox, oy = zip(*[to_xy(lat, lon) for lat, lon in outer])
    plt.plot(ox, oy, "k-", linewidth=2)

    # plot scan rectangles
    for rect in scan_rects:
        r = rect + [rect[0]]
        x, y = zip(*[to_xy(lat, lon) for lat, lon in r])
        plt.plot(x, y, "b-")

    plt.axis("equal")
    plt.xlabel("East (m)")
    plt.ylabel("North (m)")
    plt.title("Scan Rectangles Tiling")
    plt.show()


def main():
    bl_lat, bl_lon = 39.9334, 32.8597
    bl_alt = 0.0

    east_w = 800.0   # m
    north_h = 1800.0  # m

    BL = (bl_lat, bl_lon)
    BR = ned_to_gnss(bl_lat, bl_lon, bl_alt, 0.0, east_w, 0.0)[:2]
    TR = ned_to_gnss(bl_lat, bl_lon, bl_alt, north_h, east_w, 0.0)[:2]
    TL = ned_to_gnss(bl_lat, bl_lon, bl_alt, north_h, 0.0, 0.0)[:2]
    rectangle_lla = [BL, BR, TR, TL]

    scan_rects = generate_scan_rectangles_lla(
        rectangle_lla,
        alt_m=50.0,
        fov_h_deg=110.0,
        fov_v_deg=60.0,
    )

    print(f"Generated {len(scan_rects)} scan rectangles")

    plot_scan_rectangles(rectangle_lla, scan_rects)

if __name__ == "__main__":
    main()
