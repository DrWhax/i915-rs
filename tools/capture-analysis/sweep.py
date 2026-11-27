import subprocess,os,shutil,sys,json
import full
N="/dev/dri/renderD128"
def run(qp,size="352x288",extra=[],frames=3,gop=3):
    shutil.rmtree("raw",ignore_errors=True); os.mkdir("raw")
    w,h=size.split("x")
    if not os.path.exists("in_%s.yuv"%size):
        subprocess.run(["ffmpeg","-v","error","-y","-i",os.path.expanduser("~/clips/p1080.mp4"),"-frames:v","6","-vf","scale=%s:%s"%(w,h),"-pix_fmt","nv12","-f","rawvideo","in_%s.yuv"%size],check=True)
    env=dict(os.environ,IHD_DUMP_DIR="raw",LD_PRELOAD=os.path.expanduser("~/i915-vdec/tools/ihd-dump/ihd-dump.so"))
    subprocess.run(["ffmpeg","-v","error","-y","-f","rawvideo","-pix_fmt","nv12","-s",size,"-i","in_%s.yuv"%size,"-frames:v",str(frames),"-vaapi_device",N,"-vf","format=nv12,hwupload","-c:v","h264_vaapi","-low_power","1","-rc_mode","CQP","-qp",str(qp),"-g",str(gop),"-bf","0","-profile:v","high"]+extra+["out.h264"],env=env,check=True)
    res=[]
    for n in range(frames):
        objs,cs=full.full(n)
        res.append({name:list(w) for name,w in cs if name in ("7000","7002","7080","7084","7085","7086","7100","7103","7087","7088","7083","7081","7082","7004")})
        for name,w in cs:
            if name=="7001": res[-1].setdefault("7001",[]).append(list(w))
    return res
out={}
for qp in range(0,52):
    out[qp]=run(qp)
    sys.stderr.write("%d "%qp); sys.stderr.flush()
json.dump(out,open("sweep_qp.json","w"))
sizes={}
for size in ("176x144","640x360","1280x720","1920x1080","418x254"):
    sizes[size]=run(26,size)
json.dump(sizes,open("sweep_size.json","w"))
