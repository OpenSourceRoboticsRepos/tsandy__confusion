#!/usr/bin/env python
"""Rewrite example/vi_test.bag so the /tags corner order matches what ConFusion's TagMeas expects.

The bundled bag was recorded with an external detector (adrl_tag_detector/TagArray) whose corners
are ordered TOP_LEFT, TOP_RIGHT, BOTTOM_LEFT, BOTTOM_RIGHT (as also documented in msg/TagMsg.msg),
but ConFusion's tag model (src/modules/apriltag_utils.cpp: t_t_corner_ = (-s,-s),(s,-s),(s,s),(-s,s))
and its own AprilTag detector (april_tag_detector.cpp, det.p[i]) use a cyclic order around the tag.
Swapping corners 2 and 3 converts the bag to the cyclic order.

usage: fix_bag.py in.bag out.bag [--order 0,1,3,2]
"""
from __future__ import print_function
import sys
import rosbag

inp, out = sys.argv[1], sys.argv[2]
order = [0, 1, 3, 2]
if '--order' in sys.argv:
    order = [int(x) for x in sys.argv[sys.argv.index('--order') + 1].split(',')]
n = 0
with rosbag.Bag(out, 'w') as ob:
    for topic, msg, t, conn in rosbag.Bag(inp).read_messages(return_connection_header=True):
        if topic == '/tags':
            for tag in msg.tags:
                c = list(tag.corners)
                tag.corners = [c[i] for i in order]
            n += 1
        ob.write(topic, msg, t, connection_header=conn)
print('[fix_bag] reordered corners (%s) in %d /tags messages -> %s' % (','.join(map(str, order)), n, out))
