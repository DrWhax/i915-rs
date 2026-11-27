import subprocess,os,shutil,sys,json
import full
N="/dev/dri/renderD128"
KEEP=("7380","7382","7383","7080","7081","7082","7083","7084","708a","708b","7089","7390","7388","7394","7088","7087","738a")
LISTS=("7381","73a2","7385","7384","7780")
def run(qp,size="352x288",frames=3,gop=3,extra=[]):
    shutil.rmtree("raw",ignore_errors=True); os.mkdir("raw")
    if not os.path.exists("in_%s.yuv"%size):
        w,h=size.split("x"); subprocess.run(["ffmpeg","-v","error","-y","-i",os.path.expanduser("~/clips/p2160.h264"),"-frames:v","5","-vf","scale=%s:%s"%(w,h),"-pix_fmt","nv12","-f","rawvideo","in_%s.yuv"%size],check=True)
    env=dict(os.environ,IHD_DUMP_DIR="raw",LD_PRELOAD=os.path.expanduser("~/i915-vdec/tools/ihd-dump/ihd-dump.so"))
    subprocess.run(["ffmpeg","-v","error","-y","-f","rawvideo","-pix_fmt","nv12","-s",size,"-i","in_%s.yuv"%size,"-frames:v",str(frames),"-vaapi_device",N,"-vf","format=nv12,hwupload","-c:v","hevc_vaapi","-low_power","1","-rc_mode","CQP","-qp",str(qp),"-g",str(gop),"-bf","0"]+extra+["out.h265"],env=env,check=True)
    res=[]
    for n in range(0,2*frames,2):
        objs,cs=full.full(n)
        r={name:list(w) for name,w in cs if name in KEEP}
        for name,w in cs:
            if name in LISTS: r.setdefault(name+"s",[]).append(list(w))
        r["objs"]=[s for a,s in objs]
        r["fmt"]={name:full.fmt(w,objs) for name,w in cs if name in ("7382","7383","7084")}
        res.append(r)
    return res
if __name__=="__main__":
    out={}
    for qp in range(1,52):
        out[qp]=run(qp); sys.stderr.write("%d "%qp); sys.stderr.flush()
    json.dump(out,open("hevc_qp.json","w"))
    sizes={}
    for size in ("176x144","418x254","640x360","1280x720","1920x1080","3840x2160"):
        sizes[size]=run(26,size)
    json.dump(sizes,open("hevc_size.json","w"))
