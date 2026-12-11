#!/usr/bin/env python3
"""Edits tools/make_world.py in place for the suction gripper:
 - boxes become flat-faced 0.06 x 0.08 x 0.09 m (room for an AprilTag on the front face)
 - adds the 'SuctionSupervisor' robot (extern controller) that attaches/releases boxes
Run from src/mediguard_simulation:  python3 tools/patch_world_suction.py
"""
import re
import sys

path = 'tools/make_world.py'
text = open(path).read()
if 'SuctionSupervisor' in text:
    sys.exit('already patched')

text, n1 = re.subn(r'^BOX = \(.*?\)', lambda m: 'BOX = (0.06, 0.08, 0.09)', text, count=1, flags=re.M)
marker = '# dispensing bin'
supervisor = ('# invisible robot whose extern controller (suction_supervisor node) glues a box to the suction cup\n'
              'out.append(\'Robot { name "SuctionSupervisor" controller "<extern>" supervisor TRUE }\\n\')\n\n')
text, n2 = re.subn(re.escape(marker), lambda m: supervisor + marker, text, count=1)
if n1 != 1 or n2 != 1:
    sys.exit(f'patch failed (box line: {n1}, marker: {n2}); send me the file')
open(path, 'w').write(text)
print('patched', path)
