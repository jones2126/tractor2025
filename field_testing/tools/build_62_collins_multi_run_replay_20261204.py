#!/usr/bin/env python3
"""Build the December 4 multi-run review from the September inventory replay."""

import csv
import json
import math
from pathlib import Path

from build_62_collins_backyard_boundary_20261207 import build_boundary, write_geojson

SITE = Path(__file__).resolve().parents[1] / "sites/62_Collins_multi_boundary_20260915"
BASE = SITE / ("site_inventory/revisions/rev_003_20260926_REVIEW_ONLY/"
               "62_Collins_site_inventory_rev003_INTERACTIVE_REVIEW.html")
OUTPUT = SITE / "analysis/20261204_multi_run_boundary_review.html"
HANDOFF = SITE / "planning/20261207_main_backyard_boundary_handoff.json"
PROPOSAL = SITE / "planning/20261207_main_backyard_proposed_cutting_boundary.geojson"
RUNS = (
    ("20261128_manual_sensor_replay", "replay_20261128_manual.html", "Nov 28 · Manual", "#855bb1"),
    ("20261130_manual_sensor_replay", "replay_20261130_manual.html", "Nov 30 · Manual", "#c96616"),
    ("20261201_imu_boundary_auto", "replay_20261201_boundary_auto.html", "Dec 1 · Boundary run", "#087e89"),
    ("20261202_assisted_boundary_auto", "replay_20261202_assisted_boundary_auto.html", "Dec 2 · Boundary run", "#274dd8"),
)


def build(ring_layers=()):
    frame_source = SITE / "runs/20260915_133923/boundary_review/segment_02_candidate_path.csv"
    with frame_source.open(newline="", encoding="utf-8-sig") as stream:
        origin = next(csv.DictReader(stream))
    lat0, lon0 = float(origin["lat"]), float(origin["lon"])
    scale = 111320 * math.cos(math.radians(lat0))
    runs = []
    for folder, filename, title, color in RUNS:
        source = SITE / "analysis" / folder / filename
        content = source.read_text(encoding="utf-8")
        data, _ = json.JSONDecoder().raw_decode(content.split("const D=", 1)[1].lstrip())
        points = []
        for sample in data["samples"]:
            lat, lon = sample.get("lat"), sample.get("lon")
            if lat is None or lon is None or not (-90 <= lat <= 90 and -180 <= lon <= 180):
                continue
            if (sample.get("speed") or 0) <= 0.1:
                continue
            points.append([round((lon-lon0)*scale, 4), round((lat-lat0)*110540, 4),
                           sample["raw"], sample["epoch"], lat, lon,
                           sample["fix"], sample.get("actual") or "unknown"])
        if not points:
            raise ValueError(f"No moving GPS samples found for {title}")
        runs.append(dict(id=folder[:8], title=title, color=color, points=points,
                         source=f"{folder}/{filename}"))
        print(f"{title}: {len(points):,} moving GPS samples")

    base = BASE.read_text(encoding="utf-8")
    boundary = None
    if HANDOFF.exists():
        handoff = json.loads(HANDOFF.read_text(encoding="utf-8"))
        original, _ = json.JSONDecoder().raw_decode(base.split("const D=", 1)[1].lstrip())
        tree = next(o["circle"] for o in original["obstacles"] if o["id"] == "OBS-TREE-001")
        geometry, pieces, area, tree_gap = build_boundary(handoff, original["areas"], tree)
        if geometry is not None:
            write_geojson(PROPOSAL, geometry, area, [lat0, lon0, scale], handoff)
            print(f"Backyard proposal: {area:.1f} m²")
        else:
            print(f"Unresolved tree closure: chord is {tree_gap:.2f} m from the cutting exclusion")
        boundary = dict(geometry=geometry, pieces=pieces, anchors=handoff["anchors"], treeGap=tree_gap)
    panel = """<h2>Boundary review</h2>
<label><input id="backyardProposal" type="checkbox" checked> Proposed main backyard cutting boundary</label>
<button id="focusProposal">Show proposal and obstacles</button>
<p class="small" id="proposalStatus"></p>
<div id="ringLayers"></div>
<h2>Driven tracks by date</h2><div id="reviewRuns"></div>
<p class="small">Recent tracks show moving raw GPS samples. Dots mark fixes other than RTK Fixed.
The playback controls below are for September 26.</p>
<h2>Map notes</h2><div class="card">
<label>Attach notes to <select id="noteLayer"></select></label>
<p class="small">Click a visible line or sample to place a note. Use the selector if lines overlap.</p>
<p class="small" id="notePoint">Click the map to choose a point.</p>
<textarea id="noteText" rows="3" aria-label="Map note" style="width:100%" disabled></textarea>
<div class="row"><button id="saveNote" disabled>Save note</button><button id="exportNotes">Export notes (.json)</button></div>
<p class="small" id="noteStatus" role="status"></p><div id="noteList"></div></div>
"""
    title = "62 Collins · inventory and multi-run review"
    base = base.replace("62 Collins inventory revision 3 review and replay", title)
    base = base.replace("62 Collins site inventory — revision 3 candidate and field replay", title)
    base = base.replace('<h2>Map layers</h2>', panel + '<h2>Map layers</h2>', 1)
    base = base.replace("REVIEW ONLY — no autonomous mission has been generated.", "Boundary review and map notes.")
    ring_layers = [dict(layer, lines=[
        [[(lon-lon0)*scale, (lat-lat0)*110540] for lon, lat in coords]
        for coords in layer["lines"]
    ]) for layer in ring_layers]
    payload = json.dumps(dict(rings=ring_layers, origin=[lat0, lon0, scale], runs=runs, boundary=boundary), separators=(",", ":"),
                         allow_nan=False).replace("<", "\\u003c")
    extension = Path(__file__).with_name("62_collins_replay_notes_20261204.js").read_text(encoding="utf-8")
    if base.count("</script></body></html>") != 1 or base.count('id="noteLayer"') != 1:
        raise ValueError("The original replay template has changed")
    base = base.replace("});drawReplay()}", "});if ($('travel').checked) drawReplay();else updateReplayText(D.replay[replayIndex(replayT)])}")
    page = base.replace("</script></body></html>", f"\nconst reviewData={payload};\n{extension}\n</script></body></html>")
    OUTPUT.write_text(page, encoding="utf-8")
    print(OUTPUT)


if __name__ == "__main__":
    build()
