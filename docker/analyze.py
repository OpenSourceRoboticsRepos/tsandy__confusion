#!/usr/bin/env python
"""Evaluate a ConFusion TagTracker run from data/tagtracker_log.txt + node stdout.

  analyze.py <run_dir> <batchSize>          per-run metrics -> <run_dir>/metrics.json
  analyze.py --summary <out_dir> <bs> ...   table over window sizes

MHE 'filtered' = newest state of each MHE window (the online estimate),
MHE 'smoothed' = a state's value in the last window before it was marginalized,
batch          = the BatchFusor solution over all marginalized states (/trigger_batch).
"""
from __future__ import print_function
import json, math, os, re, sys
import numpy as np


def parse_log(path):
    blocks = []  # list of dicts: states, ur, po, pi
    cur = None
    mode = None
    with open(path) as f:
        for line in f:
            tok = line.split()
            if not tok:
                continue
            k = tok[0]
            if k == 'BS':
                if tok[1] != '-1':
                    cur = {'states': [], 'ur': [], 'po': [], 'pi': None}
                    blocks.append(cur)
                mode = None
            elif k == 'ST' and cur is not None:
                v = [float(x) for x in tok[1:]]
                cur['states'].append(v)
            elif k == 'SP':
                mode = 'sp' if tok[1] != '-1' else None
            elif mode == 'sp' and cur is not None and k in ('T_c_i', 'q_c_i'):
                cur.setdefault('sp', {})[k] = [float(x) for x in tok[2:]]
            elif k == 'PI' and cur is not None:
                cur['pi'] = [float(x) for x in tok[1:]]
            elif k == 'UR' and cur is not None:
                cur['ur'].extend(float(x) for x in tok[3:])  # tok[1]=t, tok[2]=sensor type
            elif k == 'PO' and cur is not None:
                cur['po'].extend(float(x) for x in tok[3:])
    return blocks


def quat_angle_deg(q1, q2):
    q1 = np.asarray(q1) / np.linalg.norm(q1)
    q2 = np.asarray(q2) / np.linalg.norm(q2)
    d = min(1.0, abs(float(np.dot(q1, q2))))
    return math.degrees(2 * math.acos(d))


def compare(est, ref):
    common = sorted(set(est) & set(ref))
    if not common:
        return None
    dp = np.array([np.linalg.norm(np.array(est[t][0:3]) - np.array(ref[t][0:3])) for t in common])
    dq = np.array([quat_angle_deg(est[t][3:7], ref[t][3:7]) for t in common])
    return {'n': len(common), 'pos_rms_mm': 1000 * float(np.sqrt(np.mean(dp ** 2))),
            'pos_max_mm': 1000 * float(dp.max()), 'rot_rms_deg': float(np.sqrt(np.mean(dq ** 2))),
            'rot_max_deg': float(dq.max())}


def qmat(q):  # Eigen coeffs order x, y, z, w
    x, y, z, w = np.asarray(q) / np.linalg.norm(q)
    return np.array([[1 - 2 * (y * y + z * z), 2 * (x * y - z * w), 2 * (x * z + y * w)],
                     [2 * (x * y + z * w), 1 - 2 * (x * x + z * z), 2 * (y * z - x * w)],
                     [2 * (x * z - y * w), 2 * (y * z + x * w), 1 - 2 * (x * x + y * y)]])


def mat2q(R):
    w = math.sqrt(max(0.0, 1 + R[0, 0] + R[1, 1] + R[2, 2])) / 2
    x = math.copysign(math.sqrt(max(0.0, 1 + R[0, 0] - R[1, 1] - R[2, 2])) / 2, R[2, 1] - R[1, 2])
    y = math.copysign(math.sqrt(max(0.0, 1 - R[0, 0] + R[1, 1] - R[2, 2])) / 2, R[0, 2] - R[2, 0])
    z = math.copysign(math.sqrt(max(0.0, 1 - R[0, 0] - R[1, 1] + R[2, 2])) / 2, R[1, 0] - R[0, 1])
    return [x, y, z, w]


def to_camera(states, sp):
    """IMU poses T_w_i -> camera poses T_w_c = T_w_i * T_c_i^-1 using that solution's own T_c_i."""
    R_ci = qmat(sp['q_c_i'])
    t_ci = np.array(sp['T_c_i'])
    p_ic = -R_ci.T.dot(t_ci)
    out = {}
    for t, v in states.items():
        R_wi = qmat(v[3:7])
        out[t] = list(np.array(v[0:3]) + R_wi.dot(p_ic)) + mat2q(R_wi.dot(R_ci.T))
    return out


def rms(x):
    x = np.asarray(x)
    return float(np.sqrt(np.mean(x ** 2))) if x.size else float('nan')


def run(d, bs):
    log = os.path.join(d, 'tagtracker_log.txt')
    node = open(os.path.join(d, 'node.log')).read()
    blocks = parse_log(log)
    # the batch block is the last one written (after /trigger_batch) and has an empty prior residual
    batch = blocks[-1] if blocks and (blocks[-1]['pi'] in (None, [])) and len(blocks[-1]['states']) > bs else None
    mhe = blocks[:-1] if batch else blocks
    filt, smooth = {}, {}
    win = []
    for b in mhe:
        st = b['states']
        win.append(len(st))
        filt[st[-1][0]] = st[-1][1:]
        for s in st:
            smooth[s[0]] = s[1:]
    bmap = {s[0]: s[1:] for s in batch['states']} if batch else {}
    timing = [(int(a), float(b)) for a, b in re.findall(r'\[timing\] states=(\d+) t_update=([0-9.eE+-]+)', node)]
    tu = np.array([b for a, b in timing]) * 1000 if timing else np.array([])
    by_n = {}
    for n, t in timing:
        by_n.setdefault(n, []).append(t * 1000)
    m = {
        'batchSize': bs,
        'mhe_updates': len(mhe), 'window_states_max': max(win) if win else 0,
        'mhe_updates_at_full_window': sum(1 for w in win if w == bs),
        'batch_states': len(bmap),
        'dropped_warnings': len(re.findall(r'Had to marginalize', node)),
        'solver_failures': len(re.findall(r'Solving the MHE problem failed', node)),
        't_update_ms': {'mean': float(tu.mean()), 'median': float(np.median(tu)), 'p95': float(np.percentile(tu, 95)),
                        'max': float(tu.max())} if tu.size else None,
        't_update_ms_by_states': {str(n): round(float(np.mean(v)), 2) for n, v in sorted(by_n.items())},
        'filtered_vs_batch': compare(filt, bmap),
        'mhe_smoothed_vs_batch': compare(smooth, bmap),
        'filtered_cam_vs_batch': None, 'mhe_smoothed_cam_vs_batch': None,
        'tag_residual_rms_mhe': rms([x for b in mhe for x in b['ur']]),
        'tag_residual_rms_batch': rms(batch['ur']) if batch else None,
        'imu_residual_rms_mhe': rms([x for b in mhe for x in b['po']]),
        'imu_residual_rms_batch': rms(batch['po']) if batch else None,
    }
    sp_mhe = next((b['sp'] for b in mhe if 'sp' in b and len(b['sp']) == 2), None)
    if bmap and sp_mhe and batch.get('sp') and len(batch['sp']) == 2:
        bcam = to_camera(bmap, batch['sp'])
        m['filtered_cam_vs_batch'] = compare(to_camera(filt, sp_mhe), bcam)
        m['mhe_smoothed_cam_vs_batch'] = compare(to_camera(smooth, sp_mhe), bcam)
        m['T_c_i_mhe'] = sp_mhe
        m['T_c_i_batch'] = batch['sp']
    if bmap:
        P = np.array([bmap[t][0:3] for t in sorted(bmap)])
        m['batch_traj_length_m'] = float(np.sum(np.linalg.norm(np.diff(P, axis=0), axis=1)))
        m['batch_duration_s'] = float(max(bmap) - min(bmap))
    json.dump(m, open(os.path.join(d, 'metrics.json'), 'w'), indent=1)
    t = m['t_update_ms'] or {}
    print('[eval] bs=%d: %d MHE updates (%d at full window of %d states), batch over %d states; '
          't_update mean %.1f ms / p95 %.1f ms / max %.1f ms; dropped-state warnings %d; solver failures %d'
          % (bs, m['mhe_updates'], m['mhe_updates_at_full_window'], bs, m['batch_states'],
             t.get('mean', float('nan')), t.get('p95', float('nan')), t.get('max', float('nan')),
             m['dropped_warnings'], m['solver_failures']))
    print('[eval] bs=%d: t_update by #states in window [ms]: %s' % (bs, m['t_update_ms_by_states']))
    for key in ('filtered_vs_batch', 'mhe_smoothed_vs_batch', 'filtered_cam_vs_batch', 'mhe_smoothed_cam_vs_batch'):
        c = m[key]
        if c:
            print('[eval] bs=%d: %-26s n=%d  pos RMS %.1f mm (max %.1f)  rot RMS %.2f deg (max %.2f)'
                  % (bs, key, c['n'], c['pos_rms_mm'], c['pos_max_mm'], c['rot_rms_deg'], c['rot_max_deg']))
    print('[eval] bs=%d: weighted residual RMS  tag corners MHE %.3f / batch %s ; IMU MHE %.3f / batch %s'
          % (bs, m['tag_residual_rms_mhe'], '%.3f' % m['tag_residual_rms_batch'] if batch else '-',
             m['imu_residual_rms_mhe'], '%.3f' % m['imu_residual_rms_batch'] if batch else '-'))
    if bmap:
        print('[eval] bs=%d: batch trajectory %.2f m over %.1f s' % (bs, m['batch_traj_length_m'], m['batch_duration_s']))
    ok = (m['mhe_updates'] >= 50 and m['batch_states'] >= 50 and m['mhe_smoothed_vs_batch'] is not None
          and m['mhe_smoothed_vs_batch']['pos_rms_mm'] < 100 and m['solver_failures'] == 0)
    print('[eval] bs=%d: %s' % (bs, 'OK' if ok else 'NOT OK'))
    return ok


def summary(out, sizes):
    print('[summary] IMU/cam = position RMS [mm] vs the batch solution of IMU poses / camera poses (each with its own T_c_i)')
    print('[summary] %5s %8s %9s %9s %9s %14s %14s %14s %14s %8s' % ('win', 'updates', 'tmean_ms', 'tp95_ms', 'tmax_ms',
          'filt-batch IMU', 'mhe-batch IMU', 'filt-batch cam', 'mhe-batch cam', 'tagRMS'))
    ok = True
    for bs in sizes:
        p = os.path.join(out, 'bs_%s' % bs, 'metrics.json')
        if not os.path.exists(p):
            print('[summary] %5s missing' % bs); ok = False; continue
        m = json.load(open(p))
        t = m['t_update_ms'] or {}
        f = m['filtered_vs_batch'] or {}
        s = m['mhe_smoothed_vs_batch'] or {}
        fc = m.get('filtered_cam_vs_batch') or {}
        sc = m.get('mhe_smoothed_cam_vs_batch') or {}
        nan = float('nan')
        print('[summary] %5s %8d %9.1f %9.1f %9.1f %14.1f %14.1f %14.1f %14.1f %8.3f' % (
            bs, m['mhe_updates'], t.get('mean', nan), t.get('p95', nan), t.get('max', nan),
            f.get('pos_rms_mm', nan), s.get('pos_rms_mm', nan), fc.get('pos_rms_mm', nan), sc.get('pos_rms_mm', nan),
            m['tag_residual_rms_mhe']))
    return ok


if __name__ == '__main__':
    if sys.argv[1] == '--summary':
        sys.exit(0 if summary(sys.argv[2], sys.argv[3:]) else 1)
    sys.exit(0 if run(sys.argv[1], int(sys.argv[2])) else 1)
