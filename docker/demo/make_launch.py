#!/usr/bin/env python3
"""Writes a headless copy of radar_graph_slam.launch: no RViz, no bag player. All parameters stay as upstream."""
import re
import sys

with open(sys.argv[1]) as src:
    text = src.read()
text, n_rviz = re.subn(r'\n[^\n]*<node pkg="rviz"[^\n]*', '', text)
text, n_play = re.subn(r'\n *<include file="[^"]*rosbag_play[^\n]*', '', text)
if (n_rviz, n_play) != (1, 1):
    sys.exit('unexpected launch file: rviz %d, player %d' % (n_rviz, n_play))
with open(sys.argv[2], 'w') as dst:
    dst.write(text)
