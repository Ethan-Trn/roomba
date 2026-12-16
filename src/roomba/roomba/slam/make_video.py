"""Render the SLAM run as an mp4: truth + lidar on the left, the map being built on the right.

    PYTHONPATH=src/roomba:~/venvs/slam-libs python3 -m roomba.slam.make_video docs/slam_results
"""
import pickle
import sys
from pathlib import Path

import imageio_ffmpeg
import matplotlib
matplotlib.use('Agg')
import matplotlib.pyplot as plt
import numpy as np

from roomba.slam import geometry as g
from roomba.slam import slam as S
from roomba.slam import world as W
from roomba.slam.make_figures import C, draw_world, world_in_start_frame

EVERY = 3     # render every 3rd scan -> 10 Hz / 3 = 3.3 scans/s of video time, played at 20 fps = 6x speed


def main(outdir='docs/slam_results', name='slam_simulation.mp4'):
    out = Path(outdir)
    with open(out / 'data' / 'scans.pkl', 'rb') as f:
        sc_ = pickle.load(f)
    scans, frame = sc_['scans'], sc_['start']
    tj = np.load(out / 'data' / 'trajectories.npz')
    odom_tr, gt = tj['traj_odometry'], tj['gt']
    world = W.make_apartment()
    segs, circ = world_in_start_frame(world, frame)

    plt.rcParams.update({'font.size': 11, 'axes.titleweight': 'bold'})
    fig, (a0, a1) = plt.subplots(1, 2, figsize=(14, 7.2), dpi=100)
    fig.subplots_adjust(left=0.04, right=0.99, top=0.9, bottom=0.07, wspace=0.08)
    for a in (a0, a1):
        a.set_xlim(-1.5, 9.5); a.set_ylim(-1.5, 7.5); a.set_aspect('equal'); a.set_xlabel('x (m)')
    a0.set_title('World (ground truth) and the LD06 scan')
    a1.set_title('What the robot builds: SLAM map')
    draw_world(a0, segs, circ, color='#222', lw=1.8)
    grid = S.OccupancyGrid()
    ext = [grid.origin[0], grid.origin[0] + grid.shape[0] * grid.res, grid.origin[1], grid.origin[1] + grid.shape[1] * grid.res]
    img = a1.imshow(np.full(grid.shape[::-1], 0.5), origin='lower', extent=ext, cmap='gray', vmin=0, vmax=1)
    a1.grid(False)
    a0.grid(False)
    (gt_line0,) = a0.plot([], [], color=C['gt'], lw=1.5, ls='--')
    (rays,) = a0.plot([], [], '.', color='#e0301e', ms=3)
    (rob0,) = a0.plot([], [], 'o', color=C['slam'], ms=12, mec='white', mew=1.5)
    (head0,) = a0.plot([], [], '-', color='white', lw=2)
    (gt_line1,) = a1.plot([], [], color='#b0b0b0', lw=1.2, ls='--', label='Ground truth')
    (odo_line,) = a1.plot([], [], color=C['odometry'], lw=1.5, label='Wheel odometry')
    (est_line,) = a1.plot([], [], color=C['slam'], lw=2.0, label='SLAM estimate')
    (rob1,) = a1.plot([], [], 'o', color=C['slam'], ms=10, mec='white', mew=1.5)
    a1.legend(loc='upper right', frameon=True, fontsize=9)
    txt = fig.text(0.5, 0.955, '', ha='center', fontsize=13)
    a0.set_ylabel('y (m)')

    w, h = fig.canvas.get_width_height()
    writer = imageio_ffmpeg.write_frames(str(out / name), (w, h), fps=20, codec='libx264',
                                         quality=7, macro_block_size=1, pix_fmt_in='rgba',
                                         output_params=['-pix_fmt', 'yuv420p', '-movflags', '+faststart'])
    writer.send(None)
    sl = S.Slam()
    n_frames = 0
    for i, d in enumerate(scans):
        sc = d['scan']
        o = g.between(scans[0]['odom'], d['odom'])
        pose = sl.update(sc.ranges, sc.angle_min, sc.angle_increment, o)
        if i % EVERY:
            continue
        g_pose = tuple(gt[i])
        pts, _ = S.scan_to_points(sc.ranges, sc.angle_min, sc.angle_increment)
        wp = g.transform_points(g_pose, pts)
        rays.set_data(wp[:, 0], wp[:, 1])
        gt_line0.set_data(gt[:i + 1, 0], gt[:i + 1, 1])
        rob0.set_data([g_pose[0]], [g_pose[1]])
        head0.set_data([g_pose[0], g_pose[0] + 0.25 * np.cos(g_pose[2])], [g_pose[1], g_pose[1] + 0.25 * np.sin(g_pose[2])])
        prob = np.where(sl.grid.l == 0, 0.5, 1 - sl.grid.probability())
        img.set_data(prob.T)
        tr = np.array(sl.trajectory)
        est_line.set_data(tr[:, 0], tr[:, 1])
        odo_line.set_data(odom_tr[:i + 1, 0], odom_tr[:i + 1, 1])
        gt_line1.set_data(gt[:i + 1, 0], gt[:i + 1, 1])
        rob1.set_data([pose[0]], [pose[1]])
        err = np.hypot(pose[0] - g_pose[0], pose[1] - g_pose[1]) * 100
        oerr = np.hypot(o[0] - g_pose[0], o[1] - g_pose[1]) * 100
        txt.set_text(f"t = {d['t']:5.1f} s     SLAM error {err:4.1f} cm     odometry-only error {oerr:5.0f} cm")
        fig.canvas.draw()
        writer.send(np.asarray(fig.canvas.buffer_rgba()).copy())
        n_frames += 1
        if n_frames % 50 == 0:
            print('frames', n_frames, flush=True)
    writer.close()
    print('wrote', out / name, n_frames, 'frames')


if __name__ == '__main__':
    main(*sys.argv[1:])
