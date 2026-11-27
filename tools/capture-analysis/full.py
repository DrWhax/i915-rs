import an,sys
def full(n):
    objs,cs=an.batch("raw",n); addr={a:i for i,(a,s) in enumerate(objs)}
    out=[]
    for name,w in cs:
        if name=="MI_31":
            a=w[1]|(w[2]<<32)
            if a in addr:
                out.append(("-- second level, obj %d size %d"%(addr[a],objs[addr[a]][1]),[]))
                out+=an.cmds("raw/%04d.pre.%d"%(n,addr[a])); out.append(("-- end second level",[]))
                continue
        out.append((name,w))
    return objs,out
def fmt(w,objs):
    size={a:s for a,s in objs}; o=[]; i=1; z=0
    while i<len(w):
        a=w[i]|((w[i+1] if i+1<len(w) else 0)<<32)
        if a in size and w[i]&0xfff==0 and a!=0:
            if z: o.append("0*%d"%z); z=0
            o.append("@%d[%d]"%(i,size[a])); i+=2; continue
        if w[i]==0: z+=1
        else:
            if z: o.append("0*%d"%z); z=0
            o.append("%x"%w[i])
        i+=1
    if z: o.append("0*%d"%z)
    return " ".join(o)
if __name__=="__main__":
    n=int(sys.argv[1]); objs,cs=full(n)
    for name,w in cs:
        if name.startswith("--"): print(name); continue
        if name.startswith("MI") or name=="6800": continue
        print(name,len(w),fmt(w,objs))
