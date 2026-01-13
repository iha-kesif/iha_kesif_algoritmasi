#!/usr/bin/env python3
import matplotlib.pyplot as plt

from geo_utils import (
    generate_scan_tiles_lla,
    gnss_to_ned,
    ned_to_gnss,
)

def main():
    # --- rectangle_lla oluşturma (öncekine benzer): BL + metre cinsinden boyutlar ---
    bl_lat, bl_lon = 39.9334, 32.8597
    bl_alt = 0.0

    east_w = 260.0   # m
    north_h = 180.0  # m

    BL = (bl_lat, bl_lon)
    BR = ned_to_gnss(bl_lat, bl_lon, bl_alt, 0.0, east_w, 0.0)[:2]
    TR = ned_to_gnss(bl_lat, bl_lon, bl_alt, north_h, east_w, 0.0)[:2]
    TL = ned_to_gnss(bl_lat, bl_lon, bl_alt, north_h, 0.0, 0.0)[:2]
    rectangle_lla = [BL, BR, TR, TL]

    # --- tile üret ---
    tiles = generate_scan_tiles_lla(
        rectangle_lla=rectangle_lla,
        alt_m=120.0,
        fov_h_deg=90.0,
        fov_v_deg=60.0,
        overlap=0.25,
        overshoot_m=10.0,   # kenarda açık kalmasın diye taşır
    )

    print(f"Tiles: {len(tiles)}")

    # --- plot (NED düzleminde): dış dikdörtgen + iç dikdörtgenler + merkezler ---
    def to_ne(lat, lon):
        n, e, _ = gnss_to_ned(bl_lat, bl_lon, bl_alt, lat, lon, bl_alt)
        return n, e

    # outer rectangle
    outer = rectangle_lla + [rectangle_lla[0]]
    outer_ne = [to_ne(lat, lon) for lat, lon in outer]
    outer_n = [p[0] for p in outer_ne]
    outer_e = [p[1] for p in outer_ne]

    plt.figure()
    plt.plot(outer_e, outer_n, linewidth=2)  # E vs N

    # tiles
    centers_e = []
    centers_n = []
    for t in tiles:
        rect = t["rect_lla"]
        c_lat, c_lon = t["center_lla"]

        r = rect + [rect[0]]
        r_ne = [to_ne(lat, lon) for lat, lon in r]
        rn = [p[0] for p in r_ne]
        re = [p[1] for p in r_ne]
        plt.plot(re, rn, alpha=0.6)

        cn, ce = to_ne(c_lat, c_lon)
        centers_n.append(cn)
        centers_e.append(ce)
        print(f"Tile center LLA: {c_lat:.6f}, {c_lon:.6f} -> NED: {cn:.1f}, {ce:.1f}")

    # centers (scan points)
    plt.scatter(centers_e, centers_n, marker="x")
    plt.axis("equal")
    plt.xlabel("East (m)")
    plt.ylabel("North (m)")
    plt.title("Tiled scan rectangles with overshoot + centers")
    plt.show()

if __name__ == "__main__":
    main()
