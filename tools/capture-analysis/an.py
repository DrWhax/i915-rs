import struct,sys,os,glob
def cmds(path):
    b=open(path,"rb").read(); w=struct.unpack("<%dI"%(len(b)//4),b); i=0; out=[]
    while i<len(w):
        d=w[i]; t=d>>29
        if t==0:
            op=(d>>23)&0x3f; n=1 if op<0x10 else (d&0x3f)+2; name="MI_%02x"%op
        else:
            n=1 if (d>>24)==0x68 else (d&0xfff)+2; name="%04x"%(d>>16)
        out.append((name,w[i:i+n]))
        i+=n
        if d==0x05000000: break
    return out
def batch(dirn,n):
    objs=[]
    for l in open("%s/%04d.txt"%(dirn,n)):
        if l.startswith("obj"):
            f=dict(x.split("=") for x in l.split()[2:]); objs.append((int(f["addr"],16),int(f["size"])))
    return objs, cmds("%s/%04d.pre.%d"%(dirn,n,len(objs)-1))
if __name__=="__main__":
    dirn=sys.argv[1]; frames=[int(x) for x in sys.argv[2].split(",")] if len(sys.argv)>2 else range(len(glob.glob(dirn+"/*.txt")))
    for n in frames:
        objs,cs=batch(dirn,n); size={a:s for a,s in objs}
        line=[]
        for name,w in cs:
            if name=="73b0": line.append("PIC "+" ".join("%08x"%x for x in w[1:12]))
            if name=="73b2": line.append("SEG "+" ".join("%x"%x for x in w[1:7]))
            if name=="73a0": line.append("BSD %x %x"%(w[1],w[2]))
            if name=="7381": line.append("SURF %08x %08x"%(w[1],w[2]))
            if name=="7382":
                e=[]
                for i in range(1,len(w)-1):
                    a=w[i]|(w[i+1]<<32)
                    if a in size and (w[i]&0xfff)==0: e.append("%d:%x/%d"%(i,(a>>16)&0xffff,size[a]))
                line.append("BUF "+" ".join(e))
        print(n, "\n   ".join(line))
