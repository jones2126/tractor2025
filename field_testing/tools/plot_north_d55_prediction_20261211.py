"""2026-12-11: plot an offline Pure Pursuit prediction and add it to the North replay."""

import bisect
import json
import math
from pathlib import Path
import sys

import matplotlib.pyplot as plt


ROOT = Path(__file__).resolve().parents[2]
SITE = ROOT / 'field_testing/sites/62_Collins_multi_boundary_20260915'
REPLAY = SITE / 'analysis/20261210_backyard_mission_North.html'
MISSION = SITE / 'mission_plans/20261211_backyard_mission_North_UNTESTED.txt'
PLOT = SITE / 'analysis/20261211_North_D55_path_comparison.png'
CONTROLLER = ROOT / 'tractor_rpi/pure-pursuit'
START_OVERLAY = '<!-- D55 simulation start -->'
END_OVERLAY = '<!-- D55 simulation end -->'
START_SCRIPT = '// D55 simulation start\n'
END_SCRIPT = '// D55 simulation end\n'


def trace(controller, corner_station):
    """Integrate the controller's requests with a 20 Hz kinematic bicycle model."""
    controller.progress_s = corner_station - 5.0
    controller.idx = bisect.bisect_right(controller.cumulative_s, controller.progress_s) - 1
    start, _ = controller._interpolate_path(controller.progress_s)
    x, y, heading = start[:3]
    positions, errors = [], []
    for _ in range(600):
        steer, speed = controller.compute_steering(x, y, heading)
        positions.append((x, y))
        errors.append((controller._last_route_cte, abs(controller._last_yt)))
        if abs(controller._last_yt) > 2.0:
            raise RuntimeError('The simulated run hit the current corridor limit.')
        if controller.progress_s >= corner_station + 5.0:
            return positions, errors
        travel = controller.clamp_speed(speed) * controller.period
        turn = travel * math.tan(steer) / controller.L
        x += travel * math.cos(heading + turn / 2)
        y += travel * math.sin(heading + turn / 2)
        heading += turn
    raise RuntimeError('The simulated run did not pass D55.')


def compare_plot(programmed, prediction, obstacle, waypoints, corner, errors):
    fig, ax = plt.subplots(figsize=(8.0, 7.2), layout='constrained')

    def local(points):
        return list(zip(*((x - corner[0], y - corner[1]) for x, y in points)))

    ax.fill(*local(obstacle), color='#f5dce2', alpha=.9)
    ax.plot(*local(obstacle), color='#a93654', lw=1.7, label='Mapped obstacle OBS-NEW-006')
    ax.plot(*local(programmed), color='#a15809', lw=2.3, label='Programmed path')
    ax.plot(*local(prediction), color='#006fbd', lw=2.4, linestyle='--', label='Predicted path')
    ax.scatter(0, 0, marker='x', color='#a15809', s=76, zorder=5)
    ax.annotate('131° corner\nmission row 2,857', (0, 0), xytext=(40, -12),
                textcoords='offset points', color='#80430b',
                arrowprops={'arrowstyle': '-', 'color': '#80430b'})
    label_offsets = {'D54': (9, 4), 'D55': (8, 12), 'D56': (0, 13), 'D57': (-25, -3)}
    for name, point in waypoints.items():
        x, y = point[0] - corner[0], point[1] - corner[1]
        ax.scatter(x, y, s=17, color='#a15809', zorder=5)
        ax.annotate(name, (x, y), xytext=label_offsets[name], textcoords='offset points',
                    color='#80430b', weight='semibold')

    for index in (len(prediction) // 6, 5 * len(prediction) // 6):
        x, y = prediction[index]
        next_x, next_y = prediction[index + 8]
        ax.annotate('', (next_x - corner[0], next_y - corner[1]),
                    (x - corner[0], y - corner[1]),
                    arrowprops={'arrowstyle': '-|>', 'color': '#006fbd', 'lw': 1.65})
    ax.set_aspect('equal', adjustable='box')
    ax.set_xlabel('East of the corner (m)')
    ax.set_ylabel('North of the corner (m)')
    ax.grid(color='#e6e9ed', linewidth=.65)
    ax.set_axisbelow(True)
    ax.legend(loc='upper left', framealpha=.95)
    ax.set_title('62 Collins North | Ring D near D55', loc='left', fontsize=17, weight='bold')
    cte, yt = map(max, zip(*errors))
    fig.supxlabel(f'Exported speeds, ideal steering and traction. '
                  f'Peak route CTE {cte:.2f} m. Peak |yt| {yt:.2f} m.\n'
                  'Lines show position paths. Tire and deck footprints are excluded.', fontsize=10)
    fig.savefig(PLOT, dpi=175, facecolor='white')
    plt.close(fig)


def update_replay(html, programmed, predicted, corner, replay_station, errors):
    """Insert reproducible overlays while preserving original replay geometry and notes."""
    for start, end in ((START_OVERLAY, END_OVERLAY), (START_SCRIPT, END_SCRIPT)):
        while start in html:
            before, rest = html.split(start, 1)
            html = before + rest.split(end, 1)[1].removeprefix('\n')
    cte, yt = map(max, zip(*errors))
    controls = f'''{START_OVERLAY}
<div class="toolbar"><button id="zoomD55">Zoom to D55</button></div>
<p class="small">D55 overlay: dashed blue simulation using the exported speeds. Ideal steering and traction. Peak route CTE {cte:.2f} m and |yt| {yt:.2f} m. Position paths only.</p>
{END_OVERLAY}
'''
    layers = [
        dict(id='d55-programmed', title='D55 programmed path', color='#a15809', dash=[],
             features=[dict(id='D55 programmed path', label='D55 programmed path', points=programmed)]),
        dict(id='d55-predicted', title='D55 predicted path (simulation)', color='#006fbd', dash=[7, 4],
             features=[dict(id='D55 predicted path', label='Predicted D55 path', points=predicted)]),
        dict(id='d55-corner', title='D55 corner (mission row 2,857)', color='#a15809', dash=[],
             features=[dict(id='2857', label='Mission row 2,857', marker='131° corner', points=[corner])]),
    ]
    script = START_SCRIPT + 'model.layers.push(...' + json.dumps(layers, separators=(',', ':')) + ');\n' + END_SCRIPT
    zoom = START_SCRIPT + f'''$("zoomD55").onclick = () => {{
    $("replayRun").value = "0";
    loadReplay();
    setReplayPosition({replay_station:.6f});
    for (const id of ["d55-programmed", "d55-predicted", "d55-corner", "ring-3-waypoints", "obstacles"]) {{
        toggles.get(id).checked = true;
    }}
    $("ringNumbers").checked = true;
    scale = Math.min(120, width / 10, height / 10);
    ox = width / 2 - ({corner[0]}) * scale;
    oy = height / 2 + ({corner[1]}) * scale;
    draw();
}};
''' + END_SCRIPT
    html = html.replace('<h2>Replay</h2>', controls + '<h2>Replay</h2>', 1)
    html = html.replace('const toggles = new Map();', script + 'const toggles = new Map();', 1)
    html = html.replace('loadReplay();\nnew ResizeObserver', zoom + 'loadReplay();\nnew ResizeObserver', 1)
    if html.count(START_OVERLAY) != 1 or html.count(START_SCRIPT) != 2:
        raise RuntimeError('The replay template no longer matches the overlay insertion points.')
    REPLAY.write_text(html, encoding='utf-8', newline='\n')


def main():
    sys.path.insert(0, str(CONTROLLER))
    from pure_pursuit_controller_20261022 import PurePursuit

    html = REPLAY.read_text(encoding='utf-8')
    model, _ = json.JSONDecoder().raw_decode(html.split('const model = ', 1)[1])
    lat0, lon0, east_scale = model['origin']
    features = {feature['id']: feature for layer in model['layers'] for feature in layer['features']}
    controller = PurePursuit(tracking_window_m=6, reacquire_max_advance_m=2, max_speed_mps=1)
    try:
        controller.load_path(MISSION)
        corner_index = 2857 - 1
        corner_station = controller.cumulative_s[corner_index]
        if abs(corner_station - 473.398) > .02 or not math.isclose(
            controller._angle_difference(controller.path[corner_index - 1][2],
                                         controller.path[corner_index][2]),
            math.radians(130.545), abs_tol=.001,
        ):
            raise RuntimeError('Mission row 2,857 no longer matches the reviewed D55 corner.')
        first = bisect.bisect_left(controller.cumulative_s, corner_station - 5)
        last = bisect.bisect_right(controller.cumulative_s, corner_station + 5)

        def map_point(point):
            lat, lon = controller.xy_to_latlon(*point[:2])
            return [round((lon - lon0) * east_scale, 6), round((lat - lat0) * 110540, 6)]

        programmed = [map_point(point) for point in controller.path[first:last]]
        corner = map_point(controller.path[corner_index])
        prediction, errors = trace(controller, corner_station)
        predicted = [map_point(point) for point in prediction]
    finally:
        controller.sock.close()

    waypoints = {name: features[name]['points'][0] for name in ('D54', 'D55', 'D56', 'D57')}
    compare_plot(programmed, predicted, features['OBS-NEW-006']['points'], waypoints, corner, errors)
    update_replay(html, programmed, predicted, corner, 473.398719, errors)


if __name__ == '__main__':
    main()
