import math, statistics as st, sys
sys.path.insert(0,'.')
import run_sim as rs
out=[]
for seed in range(10):
    f,n=rs.drive_profile(90.0,seed+100)
    r=rs.run(f,n,rs.DRIVE,seed+200,gbias=(0.5,-0.4,0.3))
    # time since last change in true accel
    last=-1e9; prev=None; ss=[]
    for x in r:
        if prev is None or x['a_true']!=prev: last=x['t']; prev=x['a_true']
        x['since']=x['t']-last
    steady=[x for x in r if x['since']>=0.6]
    e=[x['a_est']-x['a_true'] for x in steady]
    zero=[x for x in steady if x['a_true']==0]
    zr=[x for x in zero if abs(x['theta'])<0.5]
    zt=[x for x in zero if abs(x['theta'])>=0.5]
    out.append(dict(rms_steady=math.sqrt(st.mean(v*v for v in e)), p95_steady=sorted(abs(v) for v in e)[int(.95*len(e))],
        false_level=sum(x['shown']>0 for x in zr)/len(zr), false_ramp=sum(x['shown']>0 for x in zt)/max(1,len(zt)),
        max_ramp=max([abs(x['a_est']) for x in zt] or [0]),
        acc_hold=st.mean(x['a_est']/x['a_true'] for x in steady if x['a_true']!=0)))
for k in out[0]: print(k, round(st.mean(o[k] for o in out),3), round(max(o[k] for o in out),3))
