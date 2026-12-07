#!/usr/bin/env python3
"""Generate report figures from a run recorded by tools/record_run.py.

    python3 tools/make_figures.py runs/run_XXXX.npz            # -> figures/
    python3 tools/make_figures.py runs/run_XXXX.npz --out ../report/figures --slam

Outputs (PNG, 300 dpi; a vector PDF copy is also written next to each PNG):
  slam_map.png     SLAM occupancy map
  trajectory.png   TS-AKF estimate vs. Gazebo ground truth + error over time
  astar_path.png   A* path vs. executed trajectory on the inflated occupancy grid
  dwa_weights.png  fuzzy DWA weights (alpha, beta, gamma) and fuzzy inputs
and prints the metrics (RMSE, path length, duration) for the report tables.
All labels are in English; legends and annotations are placed outside the data
area so nothing overlaps the curves.
"""

import argparse
import math
import os

import numpy as np
import matplotlib
matplotlib.use('Agg')
import matplotlib.pyplot as plt
from matplotlib.lines import Line2D
from matplotlib.patches import Patch
from scipy.ndimage import distance_transform_edt

# ---------------------------------------------------------------- style
plt.rcParams.update({
    'font.family': 'serif',
    'font.serif': ['STIXGeneral', 'DejaVu Serif'],
    'mathtext.fontset': 'stix',
    'font.size': 10,
    'axes.titlesize': 10,
    'axes.labelsize': 10,
    'legend.fontsize': 9,
    'xtick.labelsize': 9,
    'ytick.labelsize': 9,
    'axes.linewidth': 0.8,
    'xtick.direction': 'in',
    'ytick.direction': 'in',
    'xtick.top': True,
    'ytick.right': True,
    'legend.frameon': False,
    'savefig.dpi': 300,
    'savefig.bbox': 'tight',
    'savefig.pad_inches': 0.05,
})
C_FREE = np.array([1.0, 1.0, 1.0])
C_UNKNOWN = np.array([0.87, 0.89, 0.91])
C_OCC = np.array([0.13, 0.13, 0.15])
C_INFL = np.array([0.99, 0.80, 0.62])
C_GT = '#111111'
C_EKF = '#1f6fd1'
C_SLAM = '#e07b00'
C_PATH = '#12a150'
C_ALPHA, C_BETA, C_GAMMA = '#1f6fd1', '#c0392b', '#12a150'


def save(fig, out, name):
    fig.savefig(os.path.join(out, name + '.png'))
    fig.savefig(os.path.join(out, name + '.pdf'))
    plt.close(fig)


# ---------------------------------------------------------------- helpers
def map_rgb(grid, inflate_radius_m=None, resolution=0.05):
    rgb = np.empty(grid.shape + (3,))
    rgb[:] = C_UNKNOWN
    rgb[(grid >= 0) & (grid < 50)] = C_FREE
    if inflate_radius_m:
        occ = grid >= 50
        dist = distance_transform_edt(~occ)
        r = max(1, int(math.ceil(inflate_radius_m / resolution)))
        # same rule as occupancy_grid_node: cost >= 50 inside radius -> blocked for A*
        rgb[(dist < r) & ~occ & (grid >= 0)] = C_INFL
    rgb[grid >= 50] = C_OCC
    return rgb


def known_bbox(grid, res, ox, oy, margin=0.4):
    rows, cols = np.where(grid >= 0)
    xs = np.r_[ox + cols * res, ox + (cols + 1) * res]
    ys = np.r_[oy + rows * res, oy + (rows + 1) * res]
    return xs.min() - margin, xs.max() + margin, ys.min() - margin, ys.max() + margin


def draw_map(ax, d, inflate=None, alpha=1.0, focus_xy=None, focus_margin=1.0):
    grid = d['map'].astype(int)
    res, ox, oy = d['map_info']
    rgb = map_rgb(grid, inflate, res)
    if alpha < 1.0:
        rgb = 1.0 - alpha * (1.0 - rgb)
    h, w = grid.shape
    ax.imshow(rgb, origin='lower', extent=(ox, ox + w * res, oy, oy + h * res),
              interpolation='nearest', zorder=0)
    if focus_xy is not None and len(focus_xy):
        cx0, cy0 = focus_xy.min(axis=0)
        cx1, cy1 = focus_xy.max(axis=0)
        mx, my = (cx0 + cx1) / 2, (cy0 + cy1) / 2
        hw = max((cx1 - cx0) / 2 + focus_margin, 1.5)
        hh = max((cy1 - cy0) / 2 + focus_margin, 1.5)
        hw, hh = max(hw, 0.75 * hh), max(hh, 0.75 * hw)   # avoid very thin frames
        x0, x1, y0, y1 = mx - hw, mx + hw, my - hh, my + hh
    else:
        x0, x1, y0, y1 = known_bbox(grid, res, ox, oy)
    ax.set_xlim(x0, x1)
    ax.set_ylim(y0, y1)
    ax.set_aspect('equal')
    ax.set_xlabel(r'$x$ [m]')
    ax.set_ylabel(r'$y$ [m]')
    ax.grid(True, color='#9aa3ad', lw=0.3, alpha=0.5)


def add_scalebar(ax, length=1.0, corner='lower right'):
    """1 m scale bar with a white backing box, placed in a corner."""
    x0, x1 = ax.get_xlim()
    y0, y1 = ax.get_ylim()
    W, H = x1 - x0, y1 - y0
    if corner == 'lower right':
        sx, sy = x1 - 0.05 * W - length, y0 + 0.05 * H
    else:
        sx, sy = x0 + 0.05 * W, y0 + 0.05 * H
    pad = 0.02 * W
    ax.add_patch(plt.Rectangle((sx - pad, sy - 0.025 * H), length + 2 * pad, 0.095 * H,
                               fc='white', ec='#999', lw=0.5, alpha=0.95, zorder=9))
    ax.plot([sx, sx + length], [sy, sy], color='k', lw=2.5, solid_capstyle='butt', zorder=10)
    ax.text(sx + length / 2, sy + 0.015 * H, f'{length:g} m', ha='center', va='bottom',
            fontsize=8.5, zorder=10)


def interp_pose(ref_t, src):
    x = np.interp(ref_t, src[:, 0], src[:, 1])
    y = np.interp(ref_t, src[:, 0], src[:, 2])
    yaw = np.interp(ref_t, src[:, 0], np.unwrap(src[:, 3]))
    return x, y, yaw


def wrap(a):
    return (a + np.pi) % (2 * np.pi) - np.pi


def path_length(xy):
    return float(np.sum(np.hypot(np.diff(xy[:, 0]), np.diff(xy[:, 1])))) if len(xy) > 1 else 0.0


def motion_window(gt, pad=3.0, v_thr=0.02):
    """Time span in which the robot actually moves (ground truth), +/- pad seconds."""
    if len(gt) < 3:
        return None
    dt = np.diff(gt[:, 0])
    dt[dt <= 0] = np.nan
    v = np.hypot(np.diff(gt[:, 1]), np.diff(gt[:, 2])) / dt
    moving = np.where(v > v_thr)[0]
    if len(moving) == 0:
        return None
    return gt[moving[0], 0] - pad, gt[moving[-1] + 1, 0] + pad


def legend_below(ax, handles, ncol, y=-0.13):
    ax.legend(handles=handles, loc='upper center', bbox_to_anchor=(0.5, y), ncol=ncol,
              columnspacing=1.4, handlelength=2.0)


H_START = Line2D([], [], marker='o', ls='', ms=7, mfc='white', mec='k', mew=1.5, label='Start')
H_GOAL = Line2D([], [], marker='*', ls='', ms=12, mfc='#e74c3c', mec='k', mew=0.6, label='Goal')
H_END = Line2D([], [], marker='s', ls='', ms=6.5, mfc='k', mec='white', mew=0.6, label='End')


# ---------------------------------------------------------------- figures
def fig_slam_map(d, out):
    fig, ax = plt.subplots(figsize=(6.0, 5.6))
    draw_map(ax, d)
    gt = d['gt']
    if len(gt):
        ax.plot(*gt[0, 1:3], 'o', ms=7, mfc='white', mec='k', mew=1.5, zorder=6)
    add_scalebar(ax, 2.0, 'lower left')
    handles = [Patch(fc=C_FREE, ec='#888', lw=0.5, label='Free'),
               Patch(fc=C_OCC, label='Occupied'),
               Patch(fc=C_UNKNOWN, ec='#888', lw=0.5, label='Unknown')]
    if len(gt):
        handles.append(Line2D([], [], marker='o', ls='', ms=7, mfc='white', mec='k', mew=1.5,
                              label='Robot start'))
    legend_below(ax, handles, ncol=4, y=-0.11)
    save(fig, out, 'slam_map')


def fig_trajectory(d, out, show_slam, full=False, trim=True):
    ekf, gt, slam = d['ekf'], d['gt'], d['slam']
    t0, t1 = max(ekf[0, 0], gt[0, 0]), min(ekf[-1, 0], gt[-1, 0])
    win = motion_window(gt) if trim else None
    if win:
        t0, t1 = max(t0, win[0]), min(t1, win[1])
    e = ekf[(ekf[:, 0] >= t0) & (ekf[:, 0] <= t1)]
    gx, gy, gyaw = interp_pose(e[:, 0], gt)
    pos_err = np.hypot(e[:, 1] - gx, e[:, 2] - gy)
    yaw_err = wrap(e[:, 3] - gyaw)
    rmse_pos = float(np.sqrt(np.mean(pos_err ** 2)))
    rmse_yaw = float(np.sqrt(np.mean(yaw_err ** 2)))
    tt = e[:, 0] - t0
    g = gt[(gt[:, 0] >= t0) & (gt[:, 0] <= t1)]

    fig = plt.figure(figsize=(10.0, 4.6))
    gs = fig.add_gridspec(2, 2, width_ratios=[1.0, 1.15], hspace=0.38, wspace=0.28)
    ax = fig.add_subplot(gs[:, 0])
    draw_map(ax, d, alpha=0.6, focus_xy=None if full else np.r_[g[:, 1:3], e[:, 1:3]])
    ax.plot(g[:, 1], g[:, 2], color=C_GT, lw=1.8, zorder=3)
    ax.plot(e[:, 1], e[:, 2], color=C_EKF, lw=1.5, ls='--', zorder=4)
    handles = [Line2D([], [], color=C_GT, lw=1.8, label='Ground truth'),
               Line2D([], [], color=C_EKF, lw=1.5, ls='--', label='TS-AKF')]
    if show_slam and len(slam):
        s = slam[(slam[:, 0] >= t0) & (slam[:, 0] <= t1)]
        ax.plot(s[:, 1], s[:, 2], color=C_SLAM, lw=1.0, ls=':', zorder=3)
        handles.append(Line2D([], [], color=C_SLAM, lw=1.0, ls=':', label='SLAM Toolbox'))
    ax.plot(*g[0, 1:3], 'o', ms=7, mfc='white', mec='k', mew=1.5, zorder=6)
    ax.plot(*g[-1, 1:3], 's', ms=6.5, mfc='k', mec='white', mew=0.6, zorder=6)
    handles += [H_START, H_END]
    ax.set_title('(a) Trajectory')
    legend_below(ax, handles, ncol=2, y=-0.13)

    a1 = fig.add_subplot(gs[0, 1])
    a1.plot(tt, pos_err * 100, color=C_EKF, lw=1.2)
    a1.axhline(rmse_pos * 100, color='#c0392b', lw=1.0, ls='--')
    a1.set_ylim(0, max(pos_err.max() * 100 * 1.12, rmse_pos * 100 * 1.3))
    a1.set_xlim(0, tt[-1])
    a1.set_ylabel('Position error [cm]')
    a1.set_title(f'(b) Position error  (RMSE = {rmse_pos*100:.2f} cm, dashed)')
    a1.grid(True, lw=0.3, alpha=0.6)

    a2 = fig.add_subplot(gs[1, 1], sharex=a1)
    a2.plot(tt, np.degrees(yaw_err), color=C_EKF, lw=1.2)
    a2.axhline(0, color='k', lw=0.6)
    lim = max(abs(np.degrees(yaw_err)).max() * 1.12, 1.0)
    a2.set_ylim(-lim, lim)
    a2.set_ylabel('Heading error [deg]')
    a2.set_xlabel('Time [s]')
    a2.set_title(f'(c) Heading error  (RMSE = {np.degrees(rmse_yaw):.2f}$^\\circ$'
                 f' = {rmse_yaw:.4f} rad)')
    a2.grid(True, lw=0.3, alpha=0.6)
    save(fig, out, 'trajectory')
    return dict(rmse_pos=rmse_pos, rmse_yaw=rmse_yaw, duration=float(t1 - t0), n=len(e))


def fig_astar(d, out, path_id, inflate, full=False):
    paths, gt = d['paths'], d['gt']
    if len(paths) == 0:
        print('  [astar_path] no /planned_path recorded -> skipped.')
        return {}
    ids = np.unique(paths[:, 0]).astype(int)
    if path_id is None:
        # default: longest path = initial plan for the goal (later replans get shorter)
        path_id = max(ids, key=lambda i: path_length(paths[paths[:, 0] == i][:, 2:4]))
    p = paths[paths[:, 0] == path_id]
    xy = p[:, 2:4]
    g = gt[gt[:, 0] >= p[0, 1]] if len(gt) else gt

    fig, ax = plt.subplots(figsize=(6.0, 5.6))
    draw_map(ax, d, inflate=inflate,
             focus_xy=None if full else (np.r_[xy, g[:, 1:3]] if len(g) else xy))
    if len(g):
        ax.plot(g[:, 1], g[:, 2], color=C_EKF, lw=1.6, zorder=3)
    ax.plot(xy[:, 0], xy[:, 1], color=C_PATH, lw=2.0, zorder=4)
    ax.plot(xy[1:-1, 0], xy[1:-1, 1], 'o', ms=4.5, mfc='white', mec=C_PATH, mew=1.3, zorder=5)
    ax.plot(*xy[0], 'o', ms=8, mfc='white', mec='k', mew=1.6, zorder=6)
    ax.plot(*xy[-1], '*', ms=13, mfc='#e74c3c', mec='k', mew=0.6, zorder=6)
    add_scalebar(ax, 1.0, 'lower right')
    handles = [Line2D([], [], color=C_PATH, lw=2.0, label='A* path (smoothed)'),
               Line2D([], [], color=C_EKF, lw=1.6, label='Executed trajectory'),
               Line2D([], [], marker='o', ls='', ms=4.5, mfc='white', mec=C_PATH, mew=1.3,
                      label='Waypoint'),
               H_START, H_GOAL,
               Patch(fc=C_INFL, label=f'Inflation ({inflate:.2f} m)'),
               Patch(fc=C_OCC, label='Occupied')]
    legend_below(ax, handles, ncol=3, y=-0.11)
    save(fig, out, 'astar_path')
    return dict(path_id=int(path_id), n_paths=len(ids), n_waypoints=len(xy),
                path_len=path_length(xy),
                traveled=path_length(g[:, 1:3]) if len(g) else float('nan'))


def fig_dwa_weights(d, out, trim=True):
    w = d['weights']
    if len(w) == 0:
        print('  [dwa_weights] no /dwa_weights data -> skipped.')
        return False
    win = motion_window(d['gt']) if trim and len(d['gt']) else None
    if win:
        ww = w[(w[:, 0] >= win[0]) & (w[:, 0] <= win[1])]
        w = ww if len(ww) else w
    t = w[:, 0] - w[0, 0]
    has_inputs = w.shape[1] >= 6 and np.isfinite(w[:, 4]).any()

    if has_inputs:
        fig, (ax, ax2) = plt.subplots(2, 1, figsize=(7.6, 4.8), sharex=True,
                                      gridspec_kw=dict(height_ratios=[1.5, 1.0], hspace=0.10))
    else:
        fig, ax = plt.subplots(figsize=(7.6, 3.0))
    ax.plot(t, w[:, 1], lw=1.6, color=C_ALPHA, label=r'$\alpha$ (heading)')
    ax.plot(t, w[:, 2], lw=1.6, color=C_BETA, label=r'$\beta$ (static obstacle)')
    ax.plot(t, w[:, 3], lw=1.6, color=C_GAMMA, ls='--', label=r'$\gamma$ (velocity)')
    lo, hi = np.nanmin(w[:, 1:4]), np.nanmax(w[:, 1:4])
    ax.set_ylim(max(0.0, lo - 0.05), min(1.0, hi + 0.05))
    ax.set_xlim(0, t[-1])
    ax.set_ylabel('Weight')
    ax.grid(True, lw=0.3, alpha=0.6)
    ax.legend(loc='center left', bbox_to_anchor=(1.01, 0.5))
    if has_inputs:
        ax2.plot(t, w[:, 4], lw=1.4, color='#6c3483', label=r'$d_{\mathrm{goal,norm}}$')
        ax2.plot(t, w[:, 5], lw=1.4, color='#7f8c8d', label=r'$d_{\mathrm{obs,norm}}$')
        ax2.axhline(0.5, color='k', lw=0.5, ls=':')
        ax2.set_ylim(-0.03, 1.03)
        ax2.set_yticks([0, 0.5, 1.0])
        ax2.set_ylabel('Fuzzy input')
        ax2.set_xlabel('Time [s]')
        ax2.grid(True, lw=0.3, alpha=0.6)
        ax2.legend(loc='center left', bbox_to_anchor=(1.01, 0.5))
    else:
        ax.set_xlabel('Time [s]')
    save(fig, out, 'dwa_weights')
    print(f'  [dwa_weights] alpha {w[:,1].min():.3f}-{w[:,1].max():.3f}, '
          f'beta {w[:,2].min():.3f}-{w[:,2].max():.3f}, gamma {w[:,3].min():.3f}-{w[:,3].max():.3f}')
    return True


def main():
    ap = argparse.ArgumentParser()
    ap.add_argument('run', help='.npz file from record_run.py')
    ap.add_argument('--out', default=None, help='output folder (default: figures/)')
    ap.add_argument('--slam', action='store_true', help='also plot SLAM Toolbox /pose')
    ap.add_argument('--path-id', type=int, default=None, help='select a specific A* path')
    ap.add_argument('--no-trim', action='store_true', help='keep idle time at start/end')
    ap.add_argument('--full', action='store_true', help='show whole map instead of zooming')
    ap.add_argument('--inflate', type=float, default=0.40, help='inflation radius to shade (m)')
    a = ap.parse_args()

    d = dict(np.load(a.run))
    out = a.out or os.path.join(os.path.dirname(os.path.abspath(__file__)), '..', 'figures')
    out = os.path.normpath(out)
    os.makedirs(out, exist_ok=True)
    if 'map' not in d:
        raise SystemExit('No /map in this file. Run record_run.py while SLAM is running.')

    print(f'Saving figures to: {out}')
    fig_slam_map(d, out)
    print('  slam_map        OK')
    m = None
    if len(d['ekf']) > 1 and len(d['gt']) > 1:
        m = fig_trajectory(d, out, a.slam, a.full, not a.no_trim)
        print('  trajectory      OK')
    else:
        print('  [trajectory] missing /ekf_pose or /sim_ground_truth_pose -> skipped.')
    s = fig_astar(d, out, a.path_id, a.inflate, a.full)
    if s:
        print('  astar_path      OK')
    if fig_dwa_weights(d, out, not a.no_trim):
        print('  dwa_weights     OK')

    print('\n===== Metrics for the report =====')
    if m:
        print(f'  Duration: {m["duration"]:.1f} s, {m["n"]} /ekf_pose samples')
        print(f'  RMSE_pos   = {m["rmse_pos"]:.4f} m')
        print(f'  RMSE_theta = {m["rmse_yaw"]:.4f} rad ({math.degrees(m["rmse_yaw"]):.2f} deg)')
    if s:
        print(f'  A*: path #{s["path_id"]} of {s["n_paths"]} plans, {s["n_waypoints"]} waypoints, '
              f'length {s["path_len"]:.2f} m; executed {s["traveled"]:.2f} m')


if __name__ == '__main__':
    main()
