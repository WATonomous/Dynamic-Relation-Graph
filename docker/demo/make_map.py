#!/usr/bin/env python
"""Write a small synthetic Lanelet2 map for the DRG demo.

A straight 200 m road along +x with two lanes in the same direction:
right lane  y in [-3.5, 0]  (lanelets 'R0'..'R3', centre line y = -1.75)
left lane   y in [ 0, 3.5]  (lanelets 'L0'..'L3', centre line y = +1.75)
each split into 50 m lanelets. The lane divider is dashed (lane change
allowed), the outer borders are solid. Local metric coordinates are
projected to lat/lon with a UTM projector around the given origin, the same
projector lanelet_service uses when /map_origin/{lat,lon} are set.

Usage: make_map.py <output.osm> <origin_lat> <origin_lon>
"""
from __future__ import print_function

import sys

import lanelet2
from lanelet2.core import AttributeMap, Lanelet, LaneletMap, LineString3d, Point3d, getId
from lanelet2.io import Origin
from lanelet2.projection import UtmProjector

SEG_LEN = 50.0
N_SEG = 4
LANE_W = 3.5


def line(points, kind, subtype):
    return LineString3d(getId(), points, AttributeMap({"type": kind, "subtype": subtype}))


def main():
    out, lat, lon = sys.argv[1], float(sys.argv[2]), float(sys.argv[3])
    xs = [i * SEG_LEN for i in range(N_SEG + 1)]
    # one row of points per boundary: right border, divider, left border
    rows = {y: [Point3d(getId(), x, y, 0.0) for x in xs] for y in (-LANE_W, 0.0, LANE_W)}
    lmap = LaneletMap()
    for i in range(N_SEG):
        right = line([rows[-LANE_W][i], rows[-LANE_W][i + 1]], "line_thin", "solid")
        mid = line([rows[0.0][i], rows[0.0][i + 1]], "line_thin", "dashed")
        left = line([rows[LANE_W][i], rows[LANE_W][i + 1]], "line_thin", "solid")
        attrs = {"type": "lanelet", "subtype": "road", "location": "urban",
                 "one_way": "yes", "participant:vehicle": "yes"}
        for name, lb, rb in (("R%d" % i, mid, right), ("L%d" % i, left, mid)):
            a = dict(attrs)
            a["name"] = name
            lmap.add(Lanelet(getId(), lb, rb, AttributeMap(a)))
    lanelet2.io.write(out, lmap, UtmProjector(Origin(lat, lon)))
    print("[make_map] wrote %s with %d lanelets" % (out, len(lmap.laneletLayer)))


if __name__ == "__main__":
    main()
