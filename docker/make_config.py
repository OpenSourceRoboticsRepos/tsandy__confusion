#!/usr/bin/env python
"""Write a TagTracker config from the shipped example/tagtracker_config.cfg with overrides.

usage: make_config.py base.cfg out.cfg --batchSize N [--tci shipped|150218|050119]

The shipped config activates the '250619' camera-IMU extrinsic (a 2019 rig), while the bundled
vi_test.bag has 2018-02-15 timestamps; the '150218' block (commented out upstream) is the
calibration of that date. Values are copied verbatim from the commented blocks of the config.
"""
from __future__ import print_function
import re, sys

TCI = {
    '150218': dict(px=0.035, py=0.005, pz=-0.031, qw=0.503636, qx=0.501854, qy=-0.495045, qz=0.499423),
    '050119': dict(px=0.00541319, py=0.03291809, pz=-0.03020276, qw=0.709064526551946,
                   qx=-0.705135297517446, qy=0.000526873911892, qz=-0.003381092209520),
}
base, out = sys.argv[1], sys.argv[2]
args = dict(zip(sys.argv[3::2], sys.argv[4::2]))
s = open(base).read()
if '--batchSize' in args:
    s = re.sub(r'(?m)^batchSize\s+\S+', 'batchSize\t\t\t\t\t%s' % args['--batchSize'], s)
tci = args.get('--tci', 'shipped')
if tci != 'shipped':
    v = TCI[tci]
    blk = re.search(r'(?ms)^T_c_i \{.*?^\}', s)
    new = 'T_c_i {\t; %s (selected by docker/make_config.py)\n' % tci + ''.join(
        '\t%s\t\t%r\n' % (k, v[k]) for k in ('px', 'py', 'pz', 'qw', 'qx', 'qy', 'qz')) + '}'
    s = s[:blk.start()] + new + s[blk.end():]
open(out, 'w').write(s)
print('[config] batchSize=%s T_c_i=%s -> %s' % (args.get('--batchSize', '5'), tci, out))
