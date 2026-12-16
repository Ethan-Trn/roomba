"""Make every graph for the write-up from the saved experiment data.

    PYTHONPATH=src/roomba:~/venvs/slam-libs python3 -m roomba.slam.make_figures docs/slam_results
"""
import json
import pickle
import sys
from pathlib import Path

import matplotlib
matplotlib.use('Agg')
import matplotlib.pyplot as plt
import numpy as np

from roomba.lidar import ld06
from roomba.slam import evaluate as ev
from roomba.slam import geometry as g
from roomba.slam import simulator as sim, slam as S
from roomba.slam import world as W

# fixed colour per entity (validated reference palette, light mode), never re-assigned by rank
C = {'gt': '#444444', 'slam': '#257de0', 'odometry': '#f47230', 'icp': '#00a888',
     'slam_no_deskew': '#6a4ce2', 'slam_no_odom': '#ee7fac'}
NAMES = {'gt': 'Ground truth', 'slam': 'SLAM (full)', 'odometry': 'Wheel odometry only',
         'icp': 'Scan-to-scan ICP', 'slam_no_deskew': 'SLAM, no deskew', 'slam_no_odom': 'SLAM, no odometry'}

plt.rcParams.update({'figure.dpi': 130, 'axes.spines.top': False, 'axes.spines.right': False,
                     'axes.grid': True, 'grid.color': '#e6e6e6', 'grid.linewidth': 0.6,
                     'axes.edgecolor': '#888', 'font.size': 10, 'axes.titlesize': 12,
                     'axes.titleweight': 'bold', 'lines.linewidth': 1.8})


def save(fig, out, name):
    fig.tight_layout()
    fig.savefig(out / name, dpi=130, facecolor='white')
    plt.close(fig)
    print('wrote', name)


def world_in_start_frame(world, frame):
    inv = g.inverse(frame)
    segs = np.hstack([g.transform_points(inv, world.segments[:, :2]), g.transform_points(inv, world.segments[:, 2:])])
    circ = world.circles.copy()
    circ[:, :2] = g.transform_points(inv, circ[:, :2])
    return segs, circ


def draw_world(ax, segs, circ, color='#222', lw=1.6, alpha=1.0):
    for x1, y1, x2, y2 in segs:
        ax.plot([x1, x2], [y1, y2], color=color, lw=lw, alpha=alpha, solid_capstyle='round')
    for cx, cy, r in circ:
        ax.add_patch(plt.Circle((cx, cy), r, fill=False, color=color, lw=lw, alpha=alpha))


def main(outdir='docs/slam_results'):
    out = Path(outdir)
    fig_dir = out / 'figures'
    fig_dir.mkdir(exist_ok=True)
    m = json.loads((out / 'metrics.json').read_text())
    tj = np.load(out / 'data' / 'trajectories.npz')
    mp = np.load(out / 'data' / 'slam_map.npz')
    with open(out / 'data' / 'scans.pkl', 'rb') as f:
        sc = pickle.load(f)
    scans = sc['scans']
    world = W.make_apartment()
    frame = sc['start']
    segs, circ = world_in_start_frame(world, frame)
    gt, t = tj['gt'], tj['t']
    methods = ['odometry', 'icp', 'slam_no_deskew', 'slam_no_odom', 'slam']

    # ---- 01 world + route -------------------------------------------------------------------
    fig, ax = plt.subplots(figsize=(8, 6.4))
    draw_world(ax, world.segments, world.circles)
    ax.plot(gt[:, 0] * 0, gt[:, 1] * 0, alpha=0)
    tp = np.array([g.compose(frame, tuple(p)) for p in gt])
    ax.plot(tp[:, 0], tp[:, 1], color=C['slam'], lw=1.4, label='Robot path (ground truth)')
    ax.plot(*zip(*W.ROUTE), 'o', color='#f2a600', ms=4, label='Waypoints')
    ax.plot(*W.START_POSE[:2], 's', color='#008a17', ms=9, label='Start / end (loop closure)')
    ax.set_aspect('equal'); ax.set_xlabel('x (m)'); ax.set_ylabel('y (m)')
    ax.set_title('Test apartment: 10 m x 8 m, three rooms, furniture')
    ax.legend(loc='upper center', bbox_to_anchor=(0.5, -0.1), ncol=3, frameon=False)
    save(fig, fig_dir, '01_world_and_route.png')

    # ---- 02 one raw LD06 scan -----------------------------------------------------------------
    k = 400
    s = scans[k]['scan']
    r = np.array(s.ranges)
    phi = s.angle_min + s.angle_increment * np.arange(len(r))
    ok = np.isfinite(r)
    fig = plt.figure(figsize=(11, 4.8))
    ax = fig.add_subplot(1, 2, 1)
    ax.plot(r[ok] * np.cos(phi[ok]), r[ok] * np.sin(phi[ok]), '.', ms=4, color=C['slam'])
    ax.plot(0, 0, 's', color='#f47230', ms=7)
    ax.set_aspect('equal'); ax.set_xlabel('x forward (m)'); ax.set_ylabel('y left (m)')
    ax.set_title(f'One LD06 scan, {ok.sum()} of {len(r)} points valid')
    ax = fig.add_subplot(1, 2, 2, projection='polar')
    ax.plot(phi[ok], r[ok], '.', ms=3, color=C['slam'])
    ax.set_title('Same scan: range vs angle'); ax.set_theta_zero_location('E')
    save(fig, fig_dir, '02_raw_ld06_scan.png')

    # ---- 03 final map vs truth ------------------------------------------------------------------
    grid = S.OccupancyGrid()
    grid.l = mp['l']
    prob = grid.probability()
    ext = [grid.origin[0], grid.origin[0] + grid.shape[0] * grid.res,
           grid.origin[1], grid.origin[1] + grid.shape[1] * grid.res]
    fig, axs = plt.subplots(1, 2, figsize=(13, 6))
    img = np.where(grid.l == 0, 0.5, 1 - prob).T
    axs[0].imshow(img, origin='lower', extent=ext, cmap='gray', vmin=0, vmax=1)
    axs[0].set_title('SLAM occupancy grid (white=free, black=occupied, gray=unknown)')
    axs[1].imshow(np.ones_like(img), origin='lower', extent=ext, cmap='gray', vmin=0, vmax=1)
    occ = grid.occupied()
    ix, iy = np.nonzero(occ)
    axs[1].plot(grid.origin[0] + (ix + 0.5) * grid.res, grid.origin[1] + (iy + 0.5) * grid.res, 's',
                ms=1.6, color=C['slam'], label='SLAM occupied cells')
    draw_world(axs[1], segs, circ, color='#e0301e', lw=1.0)
    axs[1].plot([], [], color='#e0301e', label='True walls')
    axs[1].set_title('Overlay on the true geometry'); axs[1].legend(loc='upper right', frameon=True)
    for a in axs:
        a.set_xlim(-1.4, 9.4); a.set_ylim(-1.4, 7.4); a.set_xlabel('x (m, start frame)'); a.grid(False)
    axs[0].set_ylabel('y (m)')
    save(fig, fig_dir, '03_map_vs_truth.png')

    # ---- 04 trajectories -------------------------------------------------------------------------
    fig, axs = plt.subplots(1, 2, figsize=(13, 6))
    for a, zoom in zip(axs, (False, True)):
        draw_world(a, segs, circ, color='#cccccc', lw=1.2)
        a.plot(gt[:, 0], gt[:, 1], color=C['gt'], lw=2.4, ls='--', label=NAMES['gt'])
        for mth in methods:
            if zoom and mth == 'odometry':
                continue
            tr = tj[f'traj_{mth}']
            a.plot(tr[:, 0], tr[:, 1], color=C[mth], lw=1.4, label=NAMES[mth])
        a.set_aspect('equal'); a.set_xlabel('x (m)')
        if zoom:
            a.set_xlim(-1.4, 9.4); a.set_ylim(-1.4, 7.4); a.set_title('Zoom: without raw odometry')
        else:
            a.set_title('Estimated trajectories (all start at the origin)')
    axs[0].set_ylabel('y (m)')
    h, l_ = axs[0].get_legend_handles_labels()
    fig.legend(h, l_, loc='lower center', ncol=6, frameon=False)
    fig.tight_layout(rect=(0, 0.06, 1, 1))
    fig.savefig(fig_dir / '04_trajectories.png', dpi=130, facecolor='white')
    plt.close(fig)

    # ---- 05 / 06 error over time -----------------------------------------------------------------
    fig, ax = plt.subplots(figsize=(9.5, 4.6))
    for mth in methods:
        pos, _ = ev.ate(tj[f'traj_{mth}'], gt)
        ax.plot(t[1:], pos[1:], color=C[mth], label=NAMES[mth])
    ax.set_yscale('log'); ax.set_xlabel('time (s)'); ax.set_ylabel('position error (m, log scale)')
    ax.set_title('Absolute trajectory error vs ground truth')
    ax.legend(frameon=False, ncol=2)
    save(fig, fig_dir, '05_position_error.png')

    fig, ax = plt.subplots(figsize=(9.5, 4.6))
    for mth in methods:
        _, yaw = ev.ate(tj[f'traj_{mth}'], gt)
        ax.plot(t[1:], np.degrees(yaw)[1:], color=C[mth], label=NAMES[mth])
    ax.set_yscale('log'); ax.set_xlabel('time (s)'); ax.set_ylabel('heading error (deg, log scale)')
    ax.set_title('Heading error vs ground truth'); ax.legend(frameon=False, ncol=2)
    save(fig, fig_dir, '06_heading_error.png')

    # ---- 07 summary bars ----------------------------------------------------------------------------
    fig, axs = plt.subplots(1, 2, figsize=(12, 4.4))
    order = methods[::-1]
    vals = [m[x]['ate_rmse_m'] for x in order]
    axs[0].barh([NAMES[x] for x in order], vals, color=[C[x] for x in order])
    for i, v in enumerate(vals):
        axs[0].text(v, i, f' {v:.2f} m', va='center')
    axs[0].set_xscale('log'); axs[0].set_xlim(0.03, 10); axs[0].set_xlabel('ATE RMSE (m, log scale)')
    axs[0].set_title('Position error'); axs[0].grid(axis='y', visible=False)
    vals = [m[x]['yaw_rmse_deg'] for x in order]
    axs[1].barh([NAMES[x] for x in order], vals, color=[C[x] for x in order])
    for i, v in enumerate(vals):
        axs[1].text(v, i, f' {v:.1f} deg', va='center')
    axs[1].set_xscale('log'); axs[1].set_xlim(0.3, 300); axs[1].set_xlabel('heading RMSE (deg, log scale)')
    axs[1].set_title('Heading error'); axs[1].grid(axis='y', visible=False)
    axs[1].set_yticklabels([])
    save(fig, fig_dir, '07_summary_errors.png')

    # ---- 08 runtime and match score ---------------------------------------------------------------
    fig, axs = plt.subplots(1, 2, figsize=(12, 4.2))
    ms = tj['times'] * 1000
    axs[0].hist(ms, bins=40, color=C['slam'])
    axs[0].axvline(100, color='#ec4647', ls='--'); axs[0].text(101, axs[0].get_ylim()[1] * 0.9, '100 ms = 10 Hz budget', color='#ec4647')
    axs[0].set_xlabel('processing time per scan (ms)'); axs[0].set_ylabel('scans')
    axs[0].set_title(f'Runtime: mean {ms.mean():.0f} ms, p95 {np.percentile(ms, 95):.0f} ms (laptop CPU, 1 core)')
    axs[1].plot(t[1:], tj['scores'][1:], color=C['slam'], lw=1.0)
    axs[1].set_xlabel('time (s)'); axs[1].set_ylabel('match score (mean field value - prior penalty)')
    axs[1].set_title('Scan-match quality over time'); axs[1].set_ylim(0, 1.02)
    save(fig, fig_dir, '08_runtime_and_score.png')

    # ---- 09 correlative search surface ---------------------------------------------------------------
    sl = S.Slam()
    for d in scans[:260]:
        s_ = d['scan']
        sl.update(s_.ranges, s_.angle_min, s_.angle_increment, g.between(scans[0]['odom'], d['odom']))
    surf, off, dths = sl.matcher.last_surface
    it = int(np.argmax(surf.max(axis=(1, 2))))
    fig, axs = plt.subplots(1, 2, figsize=(12, 4.8))
    im = axs[0].imshow(surf[it].T, origin='lower', cmap='viridis',
                       extent=[off[0] - 0.02, off[-1] + 0.02, off[0] - 0.02, off[-1] + 0.02])
    j = np.unravel_index(surf[it].argmax(), surf[it].shape)
    axs[0].plot(off[j[0]], off[j[1]], 'x', color='white', ms=10, mew=2)
    axs[0].plot(0, 0, '+', color='#f47230', ms=12, mew=2)
    axs[0].set_xlabel('dx from odometry prediction (m)'); axs[0].set_ylabel('dy (m)')
    axs[0].set_title(f'Search score over (dx, dy) at best heading ({np.degrees(dths[it]):+.1f} deg)')
    axs[0].grid(False); fig.colorbar(im, ax=axs[0], label='score')
    axs[0].text(0.02, 0.04, '+ odometry guess   x best match', transform=axs[0].transAxes, color='white')
    axs[1].plot(np.degrees(dths), surf.max(axis=(1, 2)), color=C['slam'])
    axs[1].set_xlabel('dtheta from odometry prediction (deg)'); axs[1].set_ylabel('best score at that heading')
    axs[1].set_title('Score vs heading: one clear peak')
    save(fig, fig_dir, '09_correlative_search_surface.png')

    # ---- 10 field + log-odds ------------------------------------------------------------------------
    fig, axs = plt.subplots(1, 2, figsize=(13, 5.6))
    im = axs[0].imshow(mp['field'].T, origin='lower', extent=ext, cmap='magma')
    axs[0].set_title('Likelihood field F = exp(-d^2 / 2 sigma^2), sigma = 8 cm')
    fig.colorbar(im, ax=axs[0], fraction=0.04)
    im = axs[1].imshow(grid.l.T, origin='lower', extent=ext, cmap='RdBu_r', vmin=-4, vmax=4)
    axs[1].set_title('Log-odds l (blue = free, red = occupied)'); fig.colorbar(im, ax=axs[1], fraction=0.04)
    for a in axs:
        a.set_xlim(-1.4, 9.4); a.set_ylim(-1.4, 7.4); a.grid(False); a.set_xlabel('x (m)')
    save(fig, fig_dir, '10_likelihood_field_and_logodds.png')

    # ---- 11 point clouds from odometry poses vs SLAM poses -------------------------------------------
    fig, axs = plt.subplots(1, 3, figsize=(16, 5.4))
    for a, (key, ttl) in zip(axs, (('odometry', 'Scans placed with wheel odometry'),
                                  ('icp', 'Scans placed with ICP'),
                                  ('slam', 'Scans placed with SLAM poses'))):
        tr = tj[f'traj_{key}']
        P = []
        for i in range(0, len(scans), 3):
            s_ = scans[i]['scan']
            pts, _ = S.scan_to_points(s_.ranges, s_.angle_min, s_.angle_increment)
            P.append(g.transform_points(tuple(tr[i]), pts))
        P = np.concatenate(P)
        a.plot(P[:, 0], P[:, 1], ',', color='#222', alpha=0.5)
        a.set_aspect('equal'); a.set_title(ttl); a.set_xlabel('x (m)')
    axs[0].set_ylabel('y (m)')
    save(fig, fig_dir, '11_pointclouds_by_pose_source.png')

    # ---- 12 lidar noise model + parser robustness ---------------------------------------------------
    cfg = sim.SimConfig(max_time=8, byte_corrupt=0.0, dropout=0.0)
    res = sim.run(world, W.START_POSE, W.ROUTE, cfg)
    meas, truth = [], []
    for n, raw in enumerate(res.stream):
        pkt = ld06.decode_packet(raw)
        for i, p in enumerate(pkt.points):
            meas.append(p.distance_m)
            truth.append(res.true_pts[n * 12 + i])
    meas, truth = np.array(meas), np.array(truth)
    okm = np.isfinite(truth) & (meas > 0)
    resid = (meas - truth)[okm] * 100
    fig, axs = plt.subplots(1, 3, figsize=(15, 4.2))
    axs[0].hist(resid, bins=60, color=C['slam'])
    axs[0].set_xlabel('measured - true range (cm)'); axs[0].set_ylabel('points')
    axs[0].set_title(f'Range noise: sigma = {resid.std():.1f} cm')
    bins = np.linspace(0, 11, 12)
    idx = np.digitize(truth[okm], bins)
    sd = [resid[idx == b].std() if (idx == b).sum() > 20 else np.nan for b in range(1, len(bins))]
    axs[1].plot(bins[:-1] + 0.5, sd, 'o-', color=C['slam'], label='measured')
    xs = np.linspace(0.5, 10.5, 50)
    axs[1].plot(xs, (cfg.range_sigma0 + cfg.range_sigma1 * xs) * 100, '--', color='#444', label='model: 0.5 cm + 0.15% * r')
    axs[1].set_xlabel('true range (m)'); axs[1].set_ylabel('noise sigma (cm)'); axs[1].set_title('Noise grows with range')
    axs[1].legend(frameon=False)
    p = m['parser']
    lab = ['packets sent', 'accepted', 'rejected (CRC)', 'corrupted\n(injected)']
    val = [p['packets_sent'], p['packets_ok'], p['packets_bad_crc'], p['packets_corrupted_injected']]
    axs[2].bar(lab, val, color=['#888', C['slam'], C['odometry'], '#ec4647'])
    axs[2].set_yscale('log'); axs[2].set_ylabel('packets (log)')
    for i, v in enumerate(val):
        axs[2].text(i, v, f'{v}', ha='center', va='bottom')
    axs[2].set_title('LD06 byte stream with 0.3% corrupted packets'); axs[2].grid(axis='x', visible=False)
    save(fig, fig_dir, '12_lidar_noise_and_parser.png')

    # ---- 13 deskew --------------------------------------------------------------------------------------
    # find a scan with a big rotation during the sweep
    best, bi = 0, 1
    for i in range(1, len(scans)):
        dl = abs(g.between(scans[i - 1]['odom'], scans[i]['odom'])[2])
        if dl > best:
            best, bi = dl, i
    s_ = scans[bi]['scan']
    delta = g.between(scans[bi - 1]['odom'], scans[bi]['odom'])
    pts, sf = S.scan_to_points(s_.ranges, s_.angle_min, s_.angle_increment)
    dsk = S.deskew_fast(pts, sf, delta)
    fig, axs = plt.subplots(1, 2, figsize=(12, 5.2))
    tr_true = scans[bi]['true']
    for a, P, ttl in ((axs[0], pts, 'Raw scan (robot turning while the lidar spins)'),
                      (axs[1], dsk, 'After deskewing with the odometry twist')):
        wp = g.transform_points(tr_true, P)
        a.plot(wp[:, 0], wp[:, 1], '.', ms=2.5, color=C['slam'])
        draw_world(a, world.segments, world.circles, color='#e0301e', lw=0.9)
        a.set_aspect('equal'); a.set_title(ttl); a.set_xlabel('x (m, world)')
        a.set_xlim(tr_true[0] - 3, tr_true[0] + 3); a.set_ylim(tr_true[1] - 3, tr_true[1] + 3)
    axs[0].set_ylabel('y (m)')
    fig.suptitle(f'Motion distortion: robot rotated {np.degrees(best):.1f} deg during this 0.1 s scan (red = true walls)', y=1.0)
    save(fig, fig_dir, '13_deskew_effect.png')

    # ---- 14 map error histogram --------------------------------------------------------------------------
    ix, iy = np.nonzero(grid.occupied())
    cells = np.stack([grid.origin[0] + (ix + 0.5) * grid.res, grid.origin[1] + (iy + 0.5) * grid.res], 1)
    from roomba.slam.world import World
    w0 = World(segs, circ, [], [])
    d = w0.distance_to_surfaces(cells) * 100
    fig, ax = plt.subplots(figsize=(8, 4.2))
    ax.hist(d, bins=np.arange(0, 60, 2.5), color=C['slam'])
    ax.axvline(np.median(d), color='#444', ls='--'); ax.text(np.median(d) + 1, ax.get_ylim()[1] * 0.9, f'median {np.median(d):.1f} cm')
    ax.set_xlabel('distance from occupied map cell to true surface (cm)'); ax.set_ylabel('cells')
    ax.set_title('Map accuracy (grid resolution = 5 cm)')
    save(fig, fig_dir, '14_map_error_histogram.png')

    # ---- 15 ablation table as an image ----------------------------------------------------------------------
    rows = []
    for mth in methods:
        r_ = m[mth]
        rows.append([NAMES[mth], f"{r_['ate_rmse_m']:.2f}", f"{r_['ate_final_m']:.2f}", f"{r_['yaw_rmse_deg']:.1f}",
                     f"{r_['rpe_trans_rmse_cm_per_s']:.1f}",
                     f"{r_['map']['precision'] * 100:.0f}%" if 'map' in r_ else '-',
                     f"{r_['map']['completeness'] * 100:.0f}%" if 'map' in r_ else '-',
                     f"{r_['ms_per_scan_mean']:.0f}" if 'map' in r_ else '-'])
    fig, ax = plt.subplots(figsize=(13, 2.8)); ax.axis('off')
    tb = ax.table(cellText=rows, colLabels=['Method', 'ATE RMSE (m)', 'Final error (m)', 'Heading RMSE (deg)',
                                            'RPE (cm per 1 s)', 'Map precision', 'Map completeness', 'ms / scan'],
                  loc='center', cellLoc='center')
    tb.auto_set_font_size(False); tb.set_fontsize(10); tb.scale(1, 1.8)
    for (r_, c_), cell in tb.get_celld().items():
        if r_ == 0:
            cell.set_text_props(weight='bold')
    ax.set_title('Results summary', pad=6)
    save(fig, fig_dir, '15_results_table.png')

    # ---- CSV of the summary table -----------------------------------------------------------------------------
    with open(out / 'data' / 'results_summary.csv', 'w') as f:
        f.write('method,ate_rmse_m,ate_final_m,heading_rmse_deg,rpe_cm_per_s,map_precision,map_completeness,ms_per_scan\n')
        for rr in rows:
            f.write(','.join(x.replace('%', '') for x in rr) + '\n')


if __name__ == '__main__':
    main(*sys.argv[1:])
