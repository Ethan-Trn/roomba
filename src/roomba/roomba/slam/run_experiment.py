"""Run the whole experiment: simulate -> decode LD06 bytes -> 4 methods -> metrics -> data files.

    PYTHONPATH=src/roomba:~/venvs/slam-libs python3 -m roomba.slam.run_experiment [outdir]
"""
import json
import pickle
import sys
import time
from concurrent.futures import ProcessPoolExecutor
from pathlib import Path

import numpy as np

from roomba.slam import evaluate as ev
from roomba.slam import geometry as g
from roomba.slam import pipeline, simulator as sim, slam as S
from roomba.slam import world as W

METHODS = ['odometry', 'icp', 'slam_no_deskew', 'slam_no_odom', 'slam']


def run_method(args):
    name, scans, start = args
    odoms = [g.between(scans[0]['odom'], d['odom']) for d in scans]
    if name == 'odometry':
        return name, {'traj': np.array(odoms)}
    obj = {'icp': lambda: S.IcpOdometry(),
           'slam_no_deskew': lambda: S.Slam(use_deskew=False),
           'slam_no_odom': lambda: S.Slam(use_odom=False),
           'slam': lambda: S.Slam()}[name]()
    for d, o in zip(scans, odoms):
        sc = d['scan']
        obj.update(sc.ranges, sc.angle_min, sc.angle_increment, o)
    out = {'traj': np.array(obj.trajectory)}
    if hasattr(obj, 'grid'):
        out.update(l=obj.grid.l, scores=np.array(obj.scores), times=np.array(obj.times),
                   field=obj.grid.field, res=obj.grid.res, origin=obj.grid.origin)
    return name, out


def main(outdir='docs/slam_results'):
    out = Path(outdir)
    (out / 'data').mkdir(parents=True, exist_ok=True)
    world = W.make_apartment()
    cfg = sim.SimConfig()
    t = time.time()
    res = sim.run(world, W.START_POSE, W.ROUTE, cfg)
    print(f'sim: {len(res.stream)} packets, {res.pkt_time[-1]:.1f} s ({time.time() - t:.1f} s)')
    scans, stats = pipeline.bytes_to_scans(res)
    print('parser:', stats)
    # SLAM's origin is the pose at the FIRST COMPLETED SCAN (the parser drops the partial first turn),
    # so ground truth and odometry are expressed relative to that pose, not to the spawn pose.
    start = scans[0]['true']
    gt = np.array([g.between(start, d['true']) for d in scans])
    clearance = world.clearance(res.true_pose[:, :2]).min()
    print(f'min wall clearance on route: {clearance:.2f} m (robot radius {sim.ROBOT_RADIUS})')

    with ProcessPoolExecutor(len(METHODS)) as ex:
        results = dict(ex.map(run_method, [(m, scans, start) for m in METHODS]))

    metrics, rows = {}, []
    for m in METHODS:
        tr = results[m]['traj']
        pos, yaw = ev.ate(tr, gt)
        rt, rr = ev.rpe(tr, gt)
        metrics[m] = {'ate_rmse_m': float(np.sqrt((pos ** 2).mean())), 'ate_max_m': float(pos.max()),
                      'ate_final_m': float(pos[-1]), 'yaw_rmse_deg': float(np.degrees(np.sqrt((yaw ** 2).mean()))),
                      'yaw_final_deg': float(np.degrees(yaw[-1])),
                      'rpe_trans_rmse_cm_per_s': float(np.sqrt((rt ** 2).mean()) * 100),
                      'rpe_rot_rmse_deg_per_s': float(np.degrees(np.sqrt((rr ** 2).mean())))}
        if 'l' in results[m]:
            grid = S.OccupancyGrid()
            grid.l = results[m]['l']
            mm, wstart = ev.map_metrics(grid, world, start)
            metrics[m]['map'] = mm
            metrics[m]['ms_per_scan_mean'] = float(results[m]['times'].mean() * 1000)
            metrics[m]['ms_per_scan_p95'] = float(np.percentile(results[m]['times'], 95) * 1000)
        print(m, json.dumps(metrics[m], indent=1))
    metrics['parser'] = stats
    metrics['sim'] = {'duration_s': float(res.pkt_time[-1]), 'scans': len(scans),
                      'path_length_m': float(np.hypot(*np.diff(res.true_pose[:, :2], axis=0).T).sum()),
                      'min_clearance_m': float(clearance)}
    (out / 'metrics.json').write_text(json.dumps(metrics, indent=2))

    np.savez_compressed(out / 'data' / 'trajectories.npz', gt=gt, t=np.array([d['t'] for d in scans]),
                        **{f'traj_{m}': results[m]['traj'] for m in METHODS},
                        scores=results['slam']['scores'], times=results['slam']['times'],
                        times_nodeskew=results['slam_no_deskew']['times'])
    np.savez_compressed(out / 'data' / 'slam_map.npz', l=results['slam']['l'], field=results['slam']['field'],
                        res=results['slam']['res'], origin=np.array(results['slam']['origin']))
    with open(out / 'data' / 'trajectory_slam.csv', 'w') as f:
        f.write('t_s,slam_x,slam_y,slam_theta,gt_x,gt_y,gt_theta,odom_x,odom_y,odom_theta\n')
        for i, d in enumerate(scans):
            a, b, c = results['slam']['traj'][i], gt[i], results['odometry']['traj'][i]
            f.write(f"{d['t']:.3f}," + ','.join(f'{v:.5f}' for v in (*a, *b, *c)) + '\n')
    # raw material for the figures: a few scans and the packet-level stats
    with open(out / 'data' / 'scans.pkl', 'wb') as f:
        pickle.dump({'scans': scans, 'start': start, 'range_true': res.true_pts[:4500 * 3]}, f)
    return metrics


if __name__ == '__main__':
    main(*sys.argv[1:])
