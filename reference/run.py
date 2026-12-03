import numpy as np,pandas as pd,sys
from scipy.spatial.transform import Rotation as Rot
from pathlib import Path
G=9.80665; I3=np.eye(3); dt0=.002
skew=lambda x:np.array([[0,-x[2],x[1]],[x[2],0,-x[0]],[-x[1],x[0],0.]])
rot=lambda x:Rot.from_rotvec(x).as_matrix()
def runs(mask,t,minsec):
 e=np.flatnonzero(np.diff(np.r_[False,mask,False]));return [(l,r) for l,r in e.reshape(-1,2) if t[r-1]-t[l]>=minsec]
def main(path):
 d=pd.read_csv(path);t=(d.ts_us.to_numpy(dtype='int64')-int(d.ts_us.iloc[0]))*1e-6;N=len(t); ar=d[['ax','ay','az']].values;w=d[['gx','gy','gz']].values
 coef=np.array([[1.00592959,-.28288043],[.99850965,-.04802748],[.98512862,.03373420]]);a=ar*coef[:,0]+coef[:,1]
 init=t<1;am=a[init].mean(0);bg0=w[init].mean(0);ba0=am*(1-G/np.linalg.norm(am));u=am/np.linalg.norm(am);axis=np.cross(u,[0,0,1]);r0=rot(axis/np.linalg.norm(axis)*np.arctan2(np.linalg.norm(axis),u[2]));
 cs=lambda x:np.concatenate((np.zeros((1,)+x.shape[1:]),np.cumsum(x,axis=0)),axis=0)
 ca=cs(a);ca2=cs(np.sum(a*a,1));cw=cs(np.sum((w-bg0)**2,1))
 def score(l,r):
  n=r-l;avg=(ca[r]-ca[l])/n[:,None];var=np.maximum(0,(ca2[r]-ca2[l])/n-np.sum(avg*avg,1));return (var+(np.linalg.norm(avg,axis=1)-G)**2)/.075**2+(cw[r]-cw[l])/n/.006**2
 l=np.searchsorted(t,t-.1);r=np.searchsorted(t,t+.1,side='right');shoe=score(l,r);windows=runs(shoe<15,t,.3);stat=np.zeros(N,bool)
 for i,j in windows:stat[i:j]=True
 l2=np.searchsorted(t,t-.2);shoe2=score(l2,np.arange(N)+1);causal=np.zeros(N,bool)
 for i,j in runs((shoe2<15)&(t-t[l2]>.19),t,.16):causal[i:j]=t[i:j]-t[i]>=.16
 var_local=np.maximum(0,(ca2[r]-ca2[l])/(r-l)-np.sum(((ca[r]-ca[l])/(r-l)[:,None])**2,axis=1))/3
 r2=np.arange(N)+1;var_causal=np.maximum(0,(ca2[r2]-ca2[l2])/(r2-l2)-np.sum(((ca[r2]-ca[l2])/(r2-l2)[:,None])**2,axis=1))/3
 print('coef',coef,'am',am,'bg',bg0,'ba',ba0,'windows',[(t[i],t[j-1]) for i,j in windows],flush=True)
 print('causal',[(t[i],t[j-1]) for i,j in runs(causal,t,.01)],flush=True)
 def run(dim,obs,gate=False,smooth=False,caus=False,adaptive=False,blockp=False):
  mask=causal if caus else stat;I=np.eye(dim);p=np.zeros(3);v=np.zeros(3);R=r0.copy();ba=ba0.copy();bg=bg0.copy();P=np.diag([1e-6]*3+[.005**2]*3+[.005**2]*2+[.05**2]+([.05**2]*3+[.005**2]*3 if dim==15 else []));out=np.zeros((N,3));vel=out.copy();acc=out.copy();pred=np.zeros((N,dim+6));filt=pred.copy();pf=np.zeros((N,dim,dim));pp=pf.copy();phi=pf.copy();cnt=np.zeros(3,int);reject=cnt.copy();last=np.full(3,-100.);sigma=np.zeros(N);bias=np.zeros((N,6));
  def pack():return np.r_[p,v,R.ravel(),ba,bg] if dim==15 else np.r_[p,v,R.ravel()]
  def update(y,H,var,idx,do_gate):
   nonlocal P,p,v,R,ba,bg
   PH=P@H.T;S=H@PH+I3*var;K=np.linalg.solve(S,PH.T).T;nis=y@np.linalg.solve(S,y)
   if do_gate and nis>7.815:reject[idx]+=1;return
   if blockp:K[:3,:]=0
   dx=K@y;A=I-K@H;P=A@P@A.T+var*K@K.T;p+=dx[:3];v+=dx[3:6];R=R@rot(dx[6:9]);
   if dim==15:ba+=dx[9:12];bg+=dx[12:15]
   J=I.copy();J[6:9,6:9]-=.5*skew(dx[6:9]);P=J@P@J.T;P=(P+P.T)*.5;cnt[idx]+=1
  H=np.zeros((3,dim));H[:,3:6]=I3
  for k in range(np.searchsorted(t,1),N):
   if k>np.searchsorted(t,1):
    dt=t[k]-t[k-1];f0=a[k-1]-ba;f1=a[k]-ba;wm=.5*(w[k-1]+w[k])-bg;Rm=R@rot(wm*dt*.5);Rn=R@rot(wm*dt);aw=.5*(R@f0+Rn@f1)-[0,0,G];p+=v*dt+.5*aw*dt*dt;v+=aw*dt;R=Rn
    F=np.zeros((dim,dim));F[:3,3:6]=I3;F[3:6,6:9]=-Rm@skew(.5*(f0+f1));F[6:9,6:9]=-skew(wm)
    if dim==15:F[3:6,9:12]=-Rm;F[6:9,12:15]=-I3
    A=np.diag([0]*3+[.075**2*dt0]*3+[.006**2*dt0]*3+([2e-4**2]*3+[5e-4**2]*3 if dim==15 else []));gap=max(0,dt-dt0-.00001)
    if adaptive:
     # Conservative local acceleration jitter estimate and larger bias random walk, motivated by measured quiet-window changes.
     jitter=np.clip((var_causal if caus else var_local)[k], .075**2, 4.0**2); A[3:6,3:6]=I3*jitter*dt0; A[9:12,9:12]=I3*.01**2; A[12:15,12:15]=I3*.003**2
    if gap:A[3:6,3:6]+=I3*(gap**2/dt);A[6:9,6:9]+=I3*(.1**2*gap**2/dt)
    F2=F@F;Phi=I+F*dt+.5*F2*dt*dt;Ah=I+F*dt*.5+.125*F2*dt*dt;Q=dt/6*(A+4*Ah@A@Ah.T+Phi@A@Phi.T);P=Phi@P@Phi.T+Q;P=(P+P.T)*.5;phi[k]=Phi
   if smooth:pred[k]=pack();pp[k]=P
   if mask[k]:
    if t[k]-last[0]>=.01-1e-9:update(-v,H,.02**2,0,gate);last[0]=t[k]
    if obs and dim==15 and t[k]-last[1]>=.05-1e-9:
     lo=np.searchsorted(t,t[k]-.05)
     if mask[lo:k+1].all():
      H2=np.zeros((3,dim));H2[:,12:15]=I3;update(w[lo:k+1].mean(0)-bg,H2,.01**2,1,True)
      if obs==2:
       uu=R.T@[0.,0.,G];H3=np.zeros((3,dim));H3[:,6:9]=skew(uu);H3[:,9:12]=I3;update(a[lo:k+1].mean(0)-uu-ba,H3,.15**2,2,True)
      last[1]=t[k]
   out[k]=p;vel[k]=v;acc[k]=R@(a[k]-ba)-[0,0,G];sigma[k]=np.sqrt(max(np.diag(P)[:3]));bias[k]=np.r_[ba,bg]
   if smooth:filt[k]=pack();pf[k]=P
  data={'p':out,'v':vel,'a':acc,'sigma':sigma,'bias':bias}
  if smooth:
   xs=filt.copy()
   for k in range(N-2,-1,-1):
    nxt=xs[k+1];pr=pred[k+1];rf=filt[k,6:15].reshape(3,3);rp=pr[6:15].reshape(3,3);rs=nxt[6:15].reshape(3,3)
    delta=np.r_[nxt[:6]-pr[:6],Rot.from_matrix(rp.T@rs).as_rotvec(),nxt[15:]-pr[15:]]
    C=np.linalg.solve(pp[k+1],(pf[k]@phi[k+1].T).T).T;dx=C@delta;xs[k,:6]=filt[k,:6]+dx[:6];xs[k,6:15]=(rf@rot(dx[6:9])).ravel();xs[k,15:]=filt[k,15:]+dx[9:]
   data['smoothp']=xs[:,:3];data['smoothv']=xs[:,3:6]
  print(dim,obs,gate,caus,'counts',cnt,'reject',reject,'end',out[-1], 'smoothed',data.get('smoothp',out)[-1],flush=True)
  return data
 results={}
 for label,dim,obs,ad,block in [('9D_ZUPT',9,0,False,False),('15D_ZUPT',15,0,False,False),('15D_ALL',15,2,False,False),('15D_ADAPT',15,2,True,False),('15D_ADAPT_BLOCKP',15,2,True,True)]:results[label]=run(dim,obs,False,False,True,ad,block)
 out={'t':t,'shoe':shoe,'static':stat,'causal':causal,'a':a,'w':w,'windows':np.array(windows),'original':d[['px','py','pz']].values-d[['px','py','pz']].values[0],'oldv':d[['vx','vy','vz']].values}
 for name,res in results.items():
  for key,x in res.items():out[name+'_'+key]=x
 np.savez(Path(__file__).parent/'results.npz',**out)
if __name__=='__main__':main(sys.argv[1])
