#!/usr/bin/env python3
"""Assemble the December 7 backyard review proposal from the notebook handoff."""

import json
import math
from pathlib import Path

from shapely.geometry import LineString, Point, Polygon, mapping, shape
from shapely.ops import substring


def obstacle_edge_options(first, last, obstacle):
    """Return both ordered edge routes for a two-crossing segment, or its gap."""
    chord = LineString([first, last])
    rim = LineString(shape(obstacle).exterior.coords)
    hits = chord.intersection(rim)
    if chord.relate(shape(obstacle))[0] == 'F' or hits.geom_type != "MultiPoint" or len(hits.geoms) != 2:
        return None, chord.distance(rim)
    start, end = sorted(hits.geoms, key=chord.project)
    a, b = rim.project(start), rim.project(end)
    lo, hi = sorted((a, b))
    direct = list(substring(rim, lo, hi).coords)
    wrap = list(substring(rim, hi, rim.length).coords)
    wrap.extend(list(substring(rim, 0, lo).coords)[1:])
    if a > b:
        direct.reverse()
    else:
        wrap.reverse()
    south, other = sorted((direct, wrap), key=lambda arc: min(y for _, y in arc))
    return {"south": south, "other": other}, None


def build_boundary(handoff, areas, tree):
    rings = areas["backyard"]["coordinates"]
    anchors = {a["point"]: a for a in handoff["anchors"]}

    def point(number):
        anchor = anchors[number]
        return anchor["x"], anchor["y"]

    def ring_segment(first, last):
        a, b = anchors[first], anchors[last]
        if a["ring"] != b["ring"] or (a["edge"], a["fraction"]) >= (b["edge"], b["fraction"]):
            raise ValueError(f"Unsupported ring traversal: {first} to {last}")
        ring = rings[a["ring"] - 1]
        return [point(first), *map(tuple, ring[a["edge"]:b["edge"]]), point(last)]

    def tree_detour(first, last, side):
        options, gap = obstacle_edge_options(point(first), point(last), tree)
        if options is None:
            return None, gap
        return [point(first), *options[side], point(last)], None

    pieces = []
    tree_gap = None
    for step in handoff["boundary_steps"]:
        numbers = step["points"]
        method = step["method"]
        if method in {"follow_revision_3_outer_ring", "follow_revision_3_obstacle_ring"}:
            coords = ring_segment(numbers[0], numbers[-1])
        elif method == "straight_with_obstacle_detour":
            side = step["detour_side"]
            if step["obstacle_id"] != "OBS-TREE-001" or side not in {"south", "other"}:
                raise ValueError("Unexpected closure instructions")
            coords, tree_gap = tree_detour(*numbers, side)
            if coords is None:
                coords = list(map(point, numbers))
                method = "unresolved_tree_closure"
        elif method in {"straight", "straight_through_points"}:
            coords = list(map(point, numbers))
        else:
            raise ValueError(f"Unknown boundary method: {method}")
        if pieces and pieces[-1]["xy"][-1] != coords[0]:
            raise ValueError(f"Disconnected boundary at point {numbers[0]}")
        pieces.append(dict(points=numbers, method=method, xy=coords))
    outline = pieces[0]["xy"] + [p for piece in pieces[1:] for p in piece["xy"][1:]]
    if outline[0] != outline[-1]:
        raise ValueError("Boundary is not closed")
    if tree_gap is not None:
        return None, pieces, None, tree_gap
    polygon = Polygon(outline)
    if not polygon.is_valid or polygon.area <= 0:
        raise ValueError("The proposed backyard outline is invalid")
    holes = [hole for hole in rings[1:] if polygon.contains(Polygon(hole))
             and polygon.boundary.disjoint(Polygon(hole))]
    polygon = Polygon(outline, holes)
    if not polygon.is_valid:
        raise ValueError("A retained interior exclusion makes the proposal invalid")
    return mapping(polygon), pieces, polygon.area, None


def write_geojson(path, geometry, area, origin, handoff):
    lat0, lon0, scale = origin
    lonlat = [[[lon0 + x / scale, lat0 + y / 110540] for x, y in ring]
              for ring in geometry["coordinates"]]
    data = dict(type="Feature", geometry=dict(type="Polygon", coordinates=lonlat),
                properties=dict(name="Proposed main backyard outer cutting edge",
                                status="version 0, untested", area_m2=area,
                                sources=handoff["sources"]))
    Path(path).write_text(json.dumps(data, indent=2) + "\n", encoding="utf-8")
