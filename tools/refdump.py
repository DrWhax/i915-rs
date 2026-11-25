#!/usr/bin/env python3
"""Summarise reference handling in captured batches. Usage: refdump.py CAPTURE_DIR FIRST LAST"""
import struct, sys
def cmds(f):
    b=open(f,'rb').read(); w=struct.unpack('<%dI'%(len(b)//4),b); i=0; out=[]
    while i<len(w):
        d=w[i];t=d>>29
        n=(1 if ((d>>23)&0x3f)<0x10 else (d&0x3f)+2) if t==0 else (1 if (d>>24)==0x68 else (d&0xfff)+2)
        out.append((d>>16,w[i:i+n])); i+=n
        if d==0x05000000: break
    return out
d=sys.argv[1]
for k in range(int(sys.argv[2]),int(sys.argv[3])+1):
    print("== picture %d"%k)
    for op,w in cmds('%s/%04d.batch'%(d,k)):
        if op==0x7002: print(" dest %04x refs:"%(w[4]>>16 or w[1]>>16)," ".join("%04x"%(w[19+2*i]>>16) for i in range(16)))
        if op==0x7125: print(" picid:", " ".join("%04x"%((w[2+i//2]>>(16*(i%2)))&0xffff) for i in range(16)).replace(" ffff",""))
        if op==0x7100: print(" img dw3=%08x dw4=%08x dw13=%08x dw15=%08x"%(w[3],w[4],w[13],w[15]))
        if op==0x7102: print(" dmv refs:"," ".join("%04x"%(w[1+2*i]>>16) for i in range(16)),"cur %04x"%(w[34]>>16)); print(" pocs:"," ".join("%d"%(w[37+2*i]-65536) for i in range(16) if w[37+2*i]),"cur %d"%(w[69]-65536))
        if op==0x7104: print(" refidx L%d:"%w[1]," ".join("%02x"%((w[2+i//4]>>(8*(i%4)))&0xff) for i in range(32)).replace(" 80",""))
        if op==0x7103: print(" slice "+" ".join("%08x"%x for x in w[1:7]))
