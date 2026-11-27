import os,shutil,subprocess,full,an,sys
def split(w):
    i=0; out=[]
    while i<len(w):
        d=w[i]; t=d>>29
        if t==0:
            op=(d>>23)&0x3f; n=1 if op<0x10 else (d&0x3f)+2; name="MI_%02x"%op
        else:
            n=1 if (d>>24)==0x68 else (d&0xfff)+2; name="%04x"%(d>>16)
        out.append((name,list(w[i:i+n]))); i+=n
    return out
mine=[split([int(x,16) for x in l.split()[1:]]) for l in open("/tmp/mine.enc")]
step=int(sys.argv[1])
for n in range(len(mine)):
    objs,cs=full.full(n*step); size={a for a,s in objs}
    a=[c for c in mine[n] if c[0][0]=="7"]; b=[(nm,list(w)) for nm,w in cs if nm[0]=="7"]
    print("frame",n,"same command sequence:",[c[0] for c in a]==[c[0] for c in b], "" if [c[0] for c in a]==[c[0] for c in b] else ([c[0] for c in a],[c[0] for c in b]))
    for x,y in zip(a,b):
        d=[]
        for j in range(max(len(x[1]),len(y[1]))):
            xv=x[1][j] if j<len(x[1]) else None; yv=y[1][j] if j<len(y[1]) else None
            if xv==yv: continue
            # addresses differ by nature: skip words that are part of an address in either
            if yv is not None and (yv>>20) in (0xff,0xfe,0xfd,0xfc) or (xv is not None and (xv>>20)==0xfff): continue
            if yv==0xff or xv==0xff or (xv is not None and xv<0x10 and x[0] in ("7382","7383","7084") and yv is not None and yv>0xfffff): continue
            d.append((j,"%x"%xv if xv is not None else "-","%x"%yv if yv is not None else "-"))
        if d: print("  ",x[0],len(x[1]),len(y[1]),d[:10])
