#!/usr/bin/env python3
"""Print the commands in a captured batch. Usage: batchdump.py FILE [--full]"""
import struct, sys
NAMES = {0x7000:'PIPE_MODE_SELECT',0x7001:'SURFACE_STATE',0x7002:'PIPE_BUF_ADDR',0x7003:'IND_OBJ_BASE_ADDR',
 0x7004:'BSP_BUF_BASE_ADDR',0x7007:'QM_STATE',0x7100:'AVC_IMG_STATE',0x7102:'AVC_DIRECTMODE',0x7103:'AVC_SLICE_STATE',
 0x7104:'AVC_REF_IDX',0x7105:'AVC_WEIGHTOFFSET',0x7125:'AVC_PICID',0x7128:'AVC_BSD_OBJECT'}
b = open(sys.argv[1],'rb').read(); full = '--full' in sys.argv
w = struct.unpack('<%dI' % (len(b)//4), b)
i = 0
while i < len(w):
    d = w[i]; t = d >> 29
    if t == 0:
        op = (d >> 23) & 0x3f; n = 1 if op < 0x10 else (d & 0x3f) + 2; name = 'MI_%02x' % op
    else:
        n = 1 if (d >> 24) == 0x68 else (d & 0xfff) + 2; name = NAMES.get(d >> 16, '%04x' % (d >> 16))
    body = w[i+1:i+n]
    if d != 0:
        txt = ' '.join('%08x' % x for x in body)
        if not full and len(txt) > 150: txt = txt[:150] + '…'
        print('%4d %-18s %s' % (i, name, txt))
    i += n
    if d == 0x05000000: break
