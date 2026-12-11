// December 4, 2026: overlays and notes for the 62 Collins inventory replay.
const noteKey = "62-collins-multi-run-review-20261204";
let notes = [];
try {
    const saved = JSON.parse(localStorage.getItem(noteKey) || "[]");
    if (Array.isArray(saved)) notes = saved;
} catch {
    $("noteStatus").textContent = "Browser storage unavailable. Export notes before closing.";
}

const eastern = new Intl.DateTimeFormat("en-US", {
    timeZone: "America/New_York", dateStyle: "medium", timeStyle: "medium",
});
const visibleRuns = new Map();
for (const run of reviewData.runs) {
    const label = document.createElement("label");
    const input = document.createElement("input");
    input.type = "checkbox";
    input.checked = run.id === "20261202";
    input.onchange = () => draw();
    const key = document.createElement("span");
    key.className = "key";
    key.style.background = run.color;
    label.append(input, " ", key, run.title);
    $("reviewRuns").append(label);
    visibleRuns.set(run.id, input);
}
$("travel").closest("label").lastChild.textContent = " September 26 driven track";

const ringToggles = new Map();
if (reviewData.rings.length) {
    const heading = document.createElement("h2");
    heading.textContent = "Inner ring preview";
    $("ringLayers").append(heading);
}
for (const ring of reviewData.rings) {
    const input = document.createElement("input");
    input.type = "checkbox";
    input.checked = true;
    const key = document.createElement("span");
    key.className = "key";
    key.style.background = ring.color;
    const row = document.createElement("label");
    row.append(input, " ", key, ring.title);
    $("ringLayers").append(row);
    ringToggles.set(ring.id, input);
}

const layers = [
    ["nearest", "Nearest visible layer"],
    ...reviewData.rings.map(ring => [ring.id, ring.title]),
    ["boundary", "Revision 3 boundary"],
    ["20260926", "September 26 replay samples"],
    ...reviewData.runs.map(run => [run.id, run.title]),
];
for (const [value, text] of layers) $("noteLayer").add(new Option(text, value));

function drawRecentRun(run) {
    X.save();
    X.fillStyle = X.strokeStyle = run.color;
    X.globalAlpha = 0.8;
    X.lineWidth = 1.6;
    X.beginPath();
    let previous = null;
    for (const point of run.points) {
        const [x, y] = pt(point);
        const continuous = previous && point[3] - previous[3] <= 0.6
            && Math.hypot(point[0] - previous[0], point[1] - previous[1]) <= 1.5
            && point[7] === previous[7];
        if (point[6] === "RTK Fixed" && continuous && previous[6] === "RTK Fixed") {
            X.moveTo(...pt(previous));
            X.lineTo(x, y);
        } else {
            X.moveTo(x + 1.6, y);
            X.arc(x, y, 1.6, 0, Math.PI * 2);
        }
        previous = point;
    }
    X.stroke();
    X.restore();
}

function mapCoordinates(x, y) {
    const [lat0, lon0, scale] = reviewData.origin;
    return {x, y, lat: lat0 + y / 110540, lon: lon0 + x / scale};
}

function findAnchor(px, py) {
    const target = $("noteLayer").value;
    let nearest = null;
    let limit = 14;
    function consider(layer, x, y, anchor) {
        if (target !== "nearest" && target !== layer) return;
        const [sx, sy] = pt([x, y]);
        const distance = Math.hypot(px - sx, py - sy);
        if (distance < limit) {
            nearest = {...mapCoordinates(x, y), layer, ...anchor};
            limit = distance;
        }
    }
    if ($("areas").checked && ["nearest", "boundary"].includes(target)) {
        const x = (px - ox) / s, y = (oy - py) / s;
        for (const [area, geometry] of Object.entries(D.areas)) {
            polys(geometry).forEach((polygon, part) => polygon.forEach((ring, ringIndex) => {
                for (let i = 1; i < ring.length; i++) {
                    const [ax, ay] = ring[i - 1], [bx, by] = ring[i];
                    const dx = bx - ax, dy = by - ay;
                    const lengthSquared = dx * dx + dy * dy;
                    if (!lengthSquared) continue;
                    const fraction = Math.max(0, Math.min(1, ((x - ax) * dx + (y - ay) * dy) / lengthSquared));
                    consider("boundary", ax + fraction * dx, ay + fraction * dy,
                             {kind: "boundary", area, part: part + 1, ring: ringIndex + 1,
                              edge: i, fraction, caption: `Rev 3 ${area} · part ${part + 1}, ring ${ringIndex + 1}, edge ${i}`});
                }
            }));
        }
    }
    if ($("travel").checked && ["nearest", "20260926"].includes(target)) {
        D.replay.forEach((p, i) => consider("20260926", p[1], p[2], {
            kind: "replay_index", sample: i + 1, time: new Date(Date.parse(D.replayStart) + p[0] * 1000).toISOString(),
            caption: `September 26 · replay point ${i + 1}`,
        }));
    }
    for (const run of reviewData.runs) {
        if (!visibleRuns.get(run.id).checked || !["nearest", run.id].includes(target)) continue;
        for (const [x, y, sample, seconds, lat, lon, fix, mode] of run.points) {
            consider(run.id, x, y, {kind: "recorded_sample", sample, lat, lon, fix, mode,
                time: new Date(seconds * 1000).toISOString(), source: run.source,
                caption: `${run.title} · GPS sample ${sample}`});
        }
    }
    const x = (px - ox) / s, y = (oy - py) / s;
    for (const ring of reviewData.rings) {
        if (!ringToggles.get(ring.id).checked || !["nearest", ring.id].includes(target)) continue;
        ring.lines.forEach((coords, loop) => {
            for (let edge = 1; edge < coords.length; edge++) {
                const [ax, ay] = coords[edge - 1], [bx, by] = coords[edge];
                const dx = bx - ax, dy = by - ay;
                const denominator = dx * dx + dy * dy;
                if (!denominator) continue;
                const fraction = Math.max(0, Math.min(1, ((x-ax)*dx + (y-ay)*dy) / denominator));
                const caption = ring.title + (loop ? " obstacle offset" : "") + ", edge " + edge;
                consider(ring.id, ax + fraction*dx, ay + fraction*dy,
                         {kind: "inner_ring", ring: ring.ring, part: ring.part, loop,
                          edge, fraction, inward_m: ring.inward_m,
                          boundary_sha256: ring.boundary_sha256, caption});
            }
        });
    }
    return nearest;
}

let selectedAnchor = null;
let selectedId = null;
function selectNote(anchor, note = null) {
    selectedAnchor = anchor;
    selectedId = note?.id ?? null;
    const time = anchor.time ? ` · ${eastern.format(new Date(anchor.time))} Eastern` : "";
    $("notePoint").textContent = `${anchor.caption}${time} · ${anchor.lat.toFixed(8)}, ${anchor.lon.toFixed(8)}`;
    $("noteText").disabled = $("saveNote").disabled = false;
    $("noteText").value = note?.text ?? "";
    $("noteText").focus();
    draw();
}
function renderNotes() {
    $("noteList").replaceChildren();
    for (const note of notes) {
        const row = document.createElement("p");
        const button = document.createElement("button");
        button.textContent = `#${note.id} ${note.anchor.caption}`;
        button.onclick = () => {
            const r = C.getBoundingClientRect();
            ox = r.width / 2 - note.anchor.x * s;
            oy = r.height / 2 + note.anchor.y * s;
            selectNote(note.anchor, note);
        };
        const preview = document.createElement("span");
        preview.textContent = " " + note.text;
        row.append(button, preview);
        $("noteList").append(row);
    }
}
$("saveNote").onclick = () => {
    const text = $("noteText").value.trim();
    if (!selectedAnchor || !text) {
        $("noteStatus").textContent = "Enter a note before saving.";
        return;
    }
    const id = selectedId ?? (Math.max(0, ...notes.map(note => note.id)) + 1);
    const note = {id, anchor: selectedAnchor, text, updated: new Date().toISOString()};
    notes = [...notes.filter(n => n.id !== id), note].sort((a, b) => a.id - b.id);
    selectedId = id;
    try {
        localStorage.setItem(noteKey, JSON.stringify(notes));
        $("noteStatus").textContent = `Saved note #${id} in this browser. Export it to share or keep a copy.`;
    } catch {
        $("noteStatus").textContent = `Note #${id} is in memory only. Export it before closing.`;
    }
    renderNotes();
    draw();
};
$("exportNotes").onclick = () => {
    const file = new Blob([JSON.stringify({review: noteKey, notes}, null, 2)], {type: "application/json"});
    const url = URL.createObjectURL(file);
    const link = document.createElement("a");
    link.href = url;
    link.download = "62_collins_boundary_notes.json";
    link.click();
    setTimeout(() => URL.revokeObjectURL(url), 1000);
};

const originalDraw = draw;
draw = function () {
    originalDraw();
    for (const run of reviewData.runs) if (visibleRuns.get(run.id).checked) drawRecentRun(run);
    if ($("backyardProposal").checked && reviewData.boundary) {
        if (reviewData.boundary.geometry) {
            outline(reviewData.boundary.geometry, "#a21caf", 3);
        } else {
            for (const piece of reviewData.boundary.pieces) {
                line(piece.xy, "#a21caf", 3, piece.method === "unresolved_tree_closure" ? [8, 6] : []);
            }
        }
        for (const anchor of reviewData.boundary.anchors) {
            label([anchor.x, anchor.y], String(anchor.point), "#86198f");
        }
    }
    for (const ring of reviewData.rings) {
        if (!ringToggles.get(ring.id).checked) continue;
        ring.lines.forEach((coords, index) => line(coords, ring.color, 2, index ? [5, 4] : []));
    }
    for (const note of notes) label([note.anchor.x, note.anchor.y], `◆ ${note.id}`, "#7f153f");
    if (selectedAnchor) {
        X.beginPath();
        X.arc(...pt([selectedAnchor.x, selectedAnchor.y]), 5, 0, Math.PI * 2);
        X.strokeStyle = "#7f153f";
        X.lineWidth = 2;
        X.stroke();
    }
};

$("focusProposal").disabled = !reviewData.boundary;
if (reviewData.boundary) {
    const gap = reviewData.boundary.treeGap;
    $("proposalStatus").textContent = gap === null
        ? "Magenta: proposed cutting edge, starting at point 1."
        : `Magenta: proposed cutting edge. Dashed 19 → 3 closure misses the tree outline by ${gap.toFixed(2)} m; review needed.`;
}
$("focusProposal").onclick = () => {
    for (const id of ["old", "areas", "added", "evidence", "travel", "centerlineModel",
                      "polygonModel", "loops"]) $(id).checked = false;
    for (const id of ["backyardProposal", "circleModel", "labels"]) $(id).checked = true;
    for (const input of visibleRuns.values()) input.checked = false;
    const ring = reviewData.boundary.pieces.flatMap(piece => piece.xy);
    const xs = ring.map(p => p[0]), ys = ring.map(p => p[1]);
    const left = Math.min(...xs), right = Math.max(...xs);
    const bottom = Math.min(...ys), top = Math.max(...ys);
    const rect = C.getBoundingClientRect();
    s = Math.max(0.1, Math.min((rect.width - 60) / (right - left), (rect.height - 60) / (top - bottom)));
    ox = rect.width / 2 - (left + right) * s / 2;
    oy = rect.height / 2 + (bottom + top) * s / 2;
    draw();
};

let pointerStart = null;
C.addEventListener("pointerdown", event => { pointerStart = [event.clientX, event.clientY]; });
C.addEventListener("pointerleave", () => { pointerStart = null; });
C.addEventListener("pointerup", event => {
    const start = pointerStart;
    pointerStart = null;
    if (!start || event.button !== 0 || Math.hypot(event.clientX - start[0], event.clientY - start[1]) > 5) return;
    if ($("noteText").value.trim() && $("noteText").value.trim() !== notes.find(n => n.id === selectedId)?.text) {
        $("noteStatus").textContent = "Save or clear the current note before picking another point.";
        return;
    }
    const rect = C.getBoundingClientRect();
    const anchor = findAnchor(event.clientX - rect.left, event.clientY - rect.top);
    if (anchor) {
        $("noteStatus").textContent = "";
        selectNote(anchor);
    } else {
        $("noteStatus").textContent = "No point nearby on the selected visible layer. Zoom in or try Nearest visible layer.";
    }
});
renderNotes();
document.querySelectorAll('input[type="checkbox"]').forEach(input => {
    input.onchange = () => draw();
});
draw();
