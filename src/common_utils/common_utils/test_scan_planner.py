#!/usr/bin/env python3
import json
import math
import matplotlib.pyplot as plt

from geo_utils import (
    generate_lawnmower_scan_waypoints_lla,
    gnss_to_ned,
)

def to_geojson_polygon(poly_lla):
    # GeoJSON uses [lon, lat]
    coords = [[lon, lat] for (lat, lon) in poly_lla]
    if coords[0] != coords[-1]:
        coords.append(coords[0])
    return {
        "type": "Feature",
        "properties": {"name": "mission_area"},
        "geometry": {"type": "Polygon", "coordinates": [coords]},
    }

def to_geojson_line(wpts_lla):
    coords = [[lon, lat] for (lat, lon, _alt) in wpts_lla]
    return {
        "type": "Feature",
        "properties": {"name": "scan_path"},
        "geometry": {"type": "LineString", "coordinates": coords},
    }

def main():
    # Örnek: Ankara civarı (sen kendi haritadan aldığın polygonu buraya koy)
    home_lat, home_lon, home_alt = 39.9334, 32.8597, 900.0

    polygon_lla = [
        (39.9342, 32.8578),
        (39.9352, 32.8622),
        (39.9328, 32.8632),
        (39.9319, 32.8588),
    ]

    wpts = generate_lawnmower_scan_waypoints_lla(
        polygon_lla=polygon_lla,
        home_lat=home_lat,
        home_lon=home_lon,
        home_alt_msl=home_alt,
        altitude_agl_m=120.0,
        fov_h_deg=90.0,
        fov_v_deg=60.0,
        overlap=0.25,
        sweep_heading_deg=45.0,
        margin_m=0.0,
    )

    print(f"Waypoints: {len(wpts)}")
    for i, (lat, lon, alt) in enumerate(wpts[:8], 1):
        print(f"{i:02d}: {lat:.8f}, {lon:.8f}, alt={alt:.1f}")

    # Plot in local NED (meters)
    poly_xy = [gnss_to_ned(home_lat, home_lon, home_alt, lat, lon, home_alt)[:2] for lat, lon in polygon_lla]
    path_xy = [gnss_to_ned(home_lat, home_lon, home_alt, lat, lon, home_alt)[:2] for lat, lon, _ in wpts]

    px = [p[0] for p in poly_xy] + [poly_xy[0][0]]
    py = [p[1] for p in poly_xy] + [poly_xy[0][1]]

    x = [p[0] for p in path_xy]
    y = [p[1] for p in path_xy]

    plt.figure()
    plt.plot(py, px, marker="o")      # (E vs N) daha “harita gibi” durur
    plt.plot(y, x, marker=".")
    plt.axis("equal")
    plt.xlabel("East (m)")
    plt.ylabel("North (m)")
    plt.title("Lawnmower scan path (local NED)")
    plt.show()

    # Export GeoJSON (siteye atmak için)
    fc = {"type": "FeatureCollection", "features": [to_geojson_polygon(polygon_lla), to_geojson_line(wpts)]}
    with open("scan_path.geojson", "w", encoding="utf-8") as f:
        json.dump(fc, f, ensure_ascii=False, indent=2)
    print("Wrote scan_path.geojson")

if __name__ == "__main__":
    main()
