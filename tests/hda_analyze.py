"""Usage: python3 tests/hda_analyze.py disk.raw reference.wav prefix"""
import sys,wave
import numpy as np
from scipy import signal
disk,ref,prefix=sys.argv[1:]
t=np.fromfile(disk,dtype='u8,8i4,(246,2)i2',offset=4096)
t=t[:np.argmax(t['f1'][:,7]==0) or len(t)]
ns=t['f0'].astype(float)/1e9
kind,n,delay,avail,result,ack,late,seq=t['f1'].T
print('records',len(t),'lost',np.sum(np.diff(seq)-1),'bridge frames',result[kind==3].sum())
def extract(k,name):
    m=abs(kind)==k
    y=np.concatenate([a[:b] for a,b in zip(t['f2'][m],n[m])])
    with wave.open(prefix+name+'.wav','wb') as w:
        w.setparams((2,2,48000,0,'NONE','NONE'))
        w.writeframes(y.tobytes())
    return y
a=extract(1,'_bdl')
b=extract(2,'_hda')
with wave.open(ref) as f:
    x=np.frombuffer(f.readframes(f.getnframes()),'<i2').reshape(-1,2).mean(1)
def align(y):
    z=y.mean(1)
    offset=signal.correlation_lags(len(z),len(x))[np.argmax(signal.correlate(z,x,method='fft'))]
    print('length',len(y)/48000,'offset',offset)
    return offset
oa=align(a)
ob=align(b)
i=np.arange(max(0,-oa,-ob),min(len(x),len(a)-oa,len(b)-ob))
print('overlap',len(i)/48000,'A/B differing frames',np.any(a[oa+i]!=b[ob+i],axis=1).sum())
m=(kind==2)&(result>0)
end=np.cumsum(result[m])
j=(end>ob+i[0])&(end<=ob+i[-1]+1)
ts=ns[m][j]
live=(ns>=ts[0]) & (ns<=ts[-1])
print('fps',result[m][j][1:].sum()/(ts[-1]-ts[0]),'EPIPE',sum(result[live&(kind==2)]==-32),'ack max us',max(ack[live]),'late',np.ptp(late[live]))
for name,v in [('dt_ms',np.diff(ts)*1000),('delay',delay[m][j]),('avail',avail[m][j])]:
    print(name,'min/median/p99/max',np.percentile(v,[0,50,99,100]))
y=b[ob+i].astype(float)
def windows(z):
    return z[:len(z)//96*96].reshape(-1,96)
r=windows(x[i])
active=np.sqrt((r*r).mean(1))>100
print('zero windows active',sum(active & (windows(np.max(abs(y),axis=1)).max(1)==0)))
print('20ms nonzero exact repeats active',sum(active[10:] & (windows(np.max(abs(y[960:]),axis=1)).max(1)>10) & (windows(np.max(abs(y[960:]-y[:-960]),axis=1)).max(1)==0)))
def runs(mask):
    edges=np.diff(mask.astype(int),prepend=0,append=0)
    return np.where(edges==1)[0],np.where(edges==-1)[0]
for label,pcm in [('A',a[oa+i]),('B',y)]:
    start,end=runs((pcm==0).all(axis=1))
    holes=[(l,h-l) for l,h in zip(start,end) if h-l>=96 and np.max(abs(x[i[l:h]]))>300]
    print(label,'active zero runs >=96 frames',len(holes),'longest',max([n for _,n in holes],default=0))
    delta=np.max(abs(np.diff(pcm.astype(float),axis=0)),axis=1)
    print(label,'delta p99.99/max',np.percentile(delta,[99.99,100]),'steps > half scale',sum(delta>16384))
with wave.open(prefix+'_clip.wav','wb') as w:
    w.setparams((2,2,48000,0,'NONE','NONE'))
    w.writeframes(b[ob+i].tobytes())

for k in range(0,len(i)-12000,24000):
    u=i[k:k+12000]
    z=y[k:k+12000].mean(1)
    c=signal.correlate(z,x[u],mode='full',method='fft')
    print('sec %.2f lag %d corr %.4f'%(u[0]/48000,c.argmax()-len(u)+1,c.max()/max(1,np.linalg.norm(z)*np.linalg.norm(x[u]))))
# Check every possible 2 ms start without allocating a sliding matrix.
def sliding_sum(v):
    c=np.cumsum(np.r_[0,v],dtype=float)
    return c[96:]-c[:-96]
energy=sliding_sum(x[i]**2)
print('sliding silent windows with reference RMS >100',
      sum((sliding_sum(np.any(y!=0,axis=1))==0)&(energy>96*100**2)))
repeated=sliding_sum(np.any(y[960:]!=y[:-960],axis=1))==0
print('sliding 20ms nonzero repeats',
      sum(repeated & (sliding_sum(np.any(abs(y[960:])>10,axis=1))>0)))
with wave.open(ref) as f:
    stereo=np.frombuffer(f.readframes(f.getnframes()),'<i2').reshape(-1,2)[i].astype(float)
gain=(stereo*y).sum(axis=0)/(stereo**2).sum(axis=0)
residual=y-stereo*gain
print('stereo corr',np.corrcoef(stereo.ravel(),y.ravel())[0,1],
      'gain',gain,'max residual step',np.max(abs(np.diff(residual,axis=0))))
np.savetxt(prefix+'_timing.csv',np.column_stack((t['f0'][live],t['f1'][live])),
    fmt='%d',delimiter=',',header='ns,type,frames,delay,avail,result,ack_us,late,seq',comments='')
