#pragma once
// HI04S2_live navigation core, algorithm 15D_ALL_AHRS_V2.
// Base: verified reference core (nav_core_ref.h, algorithm 15D_ALL_LIVE),
// plus per-observation logging (type, NIS, applied position delta, accepted
// flag), const accessors and V2 AHRS continuous attitude feedback inside the
// nominal-state propagation. With enableAhrsFeedback=false the propagation is
// numerically identical to 15D_ALL_LIVE (covered by tests/test_nav baselines).
// nav_core_ref.h stays frozen as the original baseline.
//
// V2 model note: the AHRS feedback term modifies the gyro rate used for
// attitude propagation, so the stored error-state Jacobian F and process
// noise Q are no longer the exact linearization of the new propagation model
// (the feedback is not reflected in F/Q and reuses accelerometer information
// also consumed by the Gravity Update). V2 keeps the original P0/Q/R on
// purpose for experimentation; the exact Jacobian/covariance consistency is
// deferred to a later revision.
#include <Eigen/Dense>
#include <Eigen/Geometry>
#include <algorithm>
#include <cmath>
#include <cstdint>
#include <deque>
#include <limits>
#include <stdexcept>
#include <vector>
namespace mpu {
using V3=Eigen::Vector3d; using M3=Eigen::Matrix3d;
using V15=Eigen::Matrix<double,15,1>; using M15=Eigen::Matrix<double,15,15>;
using H3=Eigen::Matrix<double,3,15>;
inline M3 skew(const V3& x){ M3 m; m<<0,-x.z(),x.y(),x.z(),0,-x.x(),-x.y(),x.x(),0; return m; }
inline M3 expSO3(const V3& x){double n=x.norm(); if(n<1e-12)return M3::Identity()+skew(x);return Eigen::AngleAxisd(n,x/n).toRotationMatrix();}
struct Config {
 double g=9.80665, nominalDt=.002, sigA=.075, sigG=.006, sigBa=.0002, sigBg=.0005;
 double shoeA=.075,shoeG=.006,shoeThreshold=15,window=.2,minSpan=.19,confirm=.16;
 double initSec=1.,zuptPeriod=.01,auxPeriod=.05,auxWindow=.05,gate=7.815;
 double rZupt=.02*.02,rZaru=.01*.01,rGravity=.15*.15;
 double maxDt=.1,posSigmaMax=1.;
 V3 scale=V3::Ones(),offset=V3::Zero(); // a_cal = scale.cwiseProduct(a_raw) + offset
 // V2 AHRS continuous attitude feedback (propagation-internal gyro correction;
 // no position/velocity observation). With enableAhrsFeedback=false the core is
 // numerically identical to 15D_ALL_LIVE.
 bool enableAhrsFeedback=true;
 double ahrsGain=.5,ahrsAccNormThreshold=.15,ahrsAngleThresholdDeg=10.;
 static Config rectangleReference(){Config c;c.scale=V3(1.00592959,.99850965,.98512862);c.offset=V3(-.28288043,-.04802748,.03373420);return c;}
};
// Timestamps must already be unwrapped, monotonically increasing, in microseconds.
struct Sample {uint64_t ts=0; V3 a=V3::Zero(),w=V3::Zero();};
// Log of one observation attempt within a single push (ZUPT=0, ZARU=1, Gravity=2).
struct ObsLog {int type=0; bool accepted=false; double nis=0; V3 dp=V3::Zero();};
struct Output {
 bool initialized=false,valid=false,stationary=false; double t=0,score=0,sigma=0;
 V3 p=V3::Zero(),v=V3::Zero(),ba=V3::Zero(),bg=V3::Zero(),lin=V3::Zero();
 Eigen::Quaterniond q=Eigen::Quaterniond::Identity();
 int accepted[3]={0,0,0},rejected[3]={0,0,0};
 std::vector<ObsLog> obs;            // per-frame observation attempts (0..3 entries)
 uint64_t ts_us=0; double dt=0;      // bookkeeping filled by Navigator::push
 double pdiag[15]={0};               // covariance diagonal (0 before initialization)
 // V2 AHRS feedback diagnostics of this frame's propagation step (all zero
 // when the step was skipped, i.e. the first post-init priming frame):
 bool ahrsAccepted=false; V3 ahrsFeedback=V3::Zero();
 double ahrsNormErr=0,ahrsAngleDeg=0; // | |f1|-g | and gravity-direction angle (computed even if rejected)
};
class Navigator {
 struct Row {double t; V3 a,w; bool stationary=false;};
 Config c; bool haveOrigin=false,ready=false,invalid=false,havePrev=false;
 uint64_t origin=0,lastTs=0; std::vector<Row> init; std::deque<Row> hist;
 double quietStart=-1,lastZ=-100,lastAux=-100,score=0; bool stationary=false;
 V3 p=V3::Zero(),v=V3::Zero(),ba=V3::Zero(),bg=V3::Zero(),bg0=V3::Zero();
 M3 R=M3::Identity(); M15 P=M15::Zero(); Row prev{}; Output last;
 bool ahrsAccepted_=false; V3 ahrsFeedback_=V3::Zero(); double ahrsNormErr_=0,ahrsAngleDeg_=0;
 int counts[3]={0,0,0},rejects[3]={0,0,0};
 std::vector<ObsLog> curObs;
 void detect(Row row){
  hist.push_back(row); while(hist.size()>1 && hist.front().t<row.t-c.window)hist.pop_front();
  V3 mean=V3::Zero(); double sq=0,w2=0; for(const auto& z:hist){mean+=z.a;sq+=z.a.squaredNorm();w2+=(z.w-bg0).squaredNorm();}
  double n=double(hist.size()); mean/=n; double var=std::max(0.,sq/n-mean.squaredNorm());
  score=(var+std::pow(mean.norm()-c.g,2))/(c.shoeA*c.shoeA)+w2/n/(c.shoeG*c.shoeG);
  bool quiet=score<c.shoeThreshold && row.t-hist.front().t>c.minSpan;
  if(quiet){if(quietStart<0)quietStart=row.t;stationary=row.t-quietStart>=c.confirm;}
  else {quietStart=-1;stationary=false;} hist.back().stationary=stationary;
 }
 void initialize(){
  V3 am=V3::Zero(); bg0.setZero(); for(const auto& z:init){am+=z.a;bg0+=z.w;} am/=double(init.size());bg0/=double(init.size());
  if(am.norm()<1e-6)throw std::runtime_error("invalid initial acceleration");
  bg=bg0;ba=am*(1-c.g/am.norm()); V3 u=am.normalized(); V3 axis=u.cross(V3::UnitZ());
  if(axis.norm()>1e-12)R=expSO3(axis.normalized()*std::atan2(axis.norm(),u.z()));
  else R=u.z()>0?M3::Identity().eval():Eigen::AngleAxisd(std::acos(-1.),V3::UnitX()).toRotationMatrix();
  P.diagonal()<<1e-6,1e-6,1e-6,.005*.005,.005*.005,.005*.005,.005*.005,.005*.005,.05*.05,.05*.05,.05*.05,.05*.05,.005*.005,.005*.005,.005*.005;
  // Warm up the detector using only already collected initialization samples; no integration.
  for(const auto& z:init)detect(z);
  init.clear();ready=true;
 }
 void propagate(const Row& z){
  const double dt=z.t-prev.t; V3 f0=prev.a-ba,f1=z.a-ba,wm=.5*(prev.w+z.w)-bg;
  // V2 AHRS continuous attitude feedback: the accelerometer direction is used
  // as a continuous gravity-direction observation to correct the gyro rate
  // before attitude propagation. Purely propagation-internal; p/v are NOT
  // touched here and no new observation is added. See the model note in the
  // file header regarding F/Q consistency while the feedback is enabled.
  V3 feedback=V3::Zero(); bool fbAccepted=false; double fbNormErr=0,fbAngleDeg=0;
  if(c.enableAhrsFeedback){
   const double norm=f1.norm();
   if(norm>1e-6){
    fbNormErr=std::abs(norm-c.g);
    V3 gravityPred=R.transpose()*V3::UnitZ();
    V3 accDirection=f1/norm;
    double cosAngle=std::clamp(gravityPred.dot(accDirection),-1.,1.);
    double angle=std::acos(cosAngle); fbAngleDeg=angle*180./std::acos(-1.);
    if(fbNormErr<c.ahrsAccNormThreshold&&angle<c.ahrsAngleThresholdDeg*std::acos(-1.)/180.){
     feedback=2.*c.ahrsGain*accDirection.cross(gravityPred);fbAccepted=true;
    }
   }
  }
  V3 wmCorrected=wm+feedback;
  M3 Rm=R*expSO3(wmCorrected*dt*.5),Rn=R*expSO3(wmCorrected*dt);
  V3 aw=.5*(R*f0+Rn*f1)-c.g*V3::UnitZ();p+=v*dt+.5*aw*dt*dt;v+=aw*dt;R=Rn;
  ahrsAccepted_=fbAccepted;ahrsFeedback_=feedback;ahrsNormErr_=fbNormErr;ahrsAngleDeg_=fbAngleDeg;
  M15 F=M15::Zero(),A=M15::Zero(),I=M15::Identity();
  F.block<3,3>(0,3)=M3::Identity();F.block<3,3>(3,6)=-Rm*skew(.5*(f0+f1));F.block<3,3>(3,9)=-Rm;
  F.block<3,3>(6,6)=-skew(wm);F.block<3,3>(6,12)=-M3::Identity();
  double gap=std::max(0.,dt-c.nominalDt-.00001);
  A.block<3,3>(3,3)=M3::Identity()*(c.sigA*c.sigA*c.nominalDt+gap*gap/dt);
  A.block<3,3>(6,6)=M3::Identity()*(c.sigG*c.sigG*c.nominalDt+.01*gap*gap/dt);
  A.block<3,3>(9,9)=M3::Identity()*c.sigBa*c.sigBa; A.block<3,3>(12,12)=M3::Identity()*c.sigBg*c.sigBg;
  M15 F2=F*F,Phi=I+F*dt+.5*F2*dt*dt,Ah=I+F*dt*.5+.125*F2*dt*dt;
  M15 Q=dt/6*(A+4*Ah*A*Ah.transpose()+Phi*A*Phi.transpose());
  P=(Phi*P*Phi.transpose()+Q).eval();P=(.5*(P+P.transpose())).eval();
 }
 void update(const V3& y,const H3& H,double var,int i,bool gated){
  ObsLog lg; lg.type=i; lg.accepted=false;
  Eigen::Matrix<double,15,3> PH=P*H.transpose(); M3 S=H*PH+var*M3::Identity(); Eigen::LDLT<M3> l(S);
  if(l.info()!=Eigen::Success || !l.isPositive()){invalid=true;rejects[i]++;lg.nis=std::numeric_limits<double>::quiet_NaN();curObs.push_back(lg);return;}
  double nis=y.dot(l.solve(y));lg.nis=nis;
  if(!std::isfinite(nis)||nis<0||(gated&&nis>c.gate)){rejects[i]++;curObs.push_back(lg);return;}
  Eigen::Matrix<double,15,3> K=l.solve(PH.transpose()).transpose(); V15 dx=K*y;
  M15 A=M15::Identity()-K*H;P=(A*P*A.transpose()+var*K*K.transpose()).eval();
  p+=dx.segment<3>(0);v+=dx.segment<3>(3);R=R*expSO3(dx.segment<3>(6));ba+=dx.segment<3>(9);bg+=dx.segment<3>(12);
  M15 J=M15::Identity();J.block<3,3>(6,6)-=.5*skew(dx.segment<3>(6));P=(J*P*J.transpose()).eval();P=(.5*(P+P.transpose())).eval();counts[i]++;
  lg.accepted=true;lg.dp=dx.segment<3>(0);curObs.push_back(lg);
 }
public:
 explicit Navigator(Config cfg=Config{}):c(cfg){}
 void reset(){*this=Navigator(c);}
 const Config& config()const{return c;}
 bool isInvalid()const{return invalid;}
 bool isReady()const{return ready;}
 // A corrupt/saturated frame or major gap ends the valid navigation interval; only explicit reset restarts.
 void invalidate(){invalid=true;last.valid=false;}
 Output push(const Sample& s){
  curObs.clear();
  if(invalid)return last;
  if(!s.a.allFinite()||!s.w.allFinite()){invalidate();return last;}
  if(haveOrigin&&s.ts<=lastTs)return last; // caller logs duplicates/out-of-order; never integrate twice
  if(haveOrigin && double(s.ts-lastTs)*1e-6>c.maxDt){invalidate();return last;}
  if(!haveOrigin){origin=s.ts;haveOrigin=true;}lastTs=s.ts;
  Row z{double(s.ts-origin)*1e-6,c.scale.cwiseProduct(s.a)+c.offset,s.w,false};
  if(!ready){if(z.t<c.initSec){init.push_back(z);last.t=z.t;return last;} if(init.size()<2){invalidate();return last;}initialize();}
  if(havePrev)propagate(z); // first post-init frame is priming only, but can receive observations
  detect(z);
  if(stationary){
   if(z.t-lastZ>=c.zuptPeriod-1e-9){H3 H=H3::Zero();H.block<3,3>(0,3)=M3::Identity();update(-v,H,c.rZupt,0,false);lastZ=z.t;}
   if(z.t-lastAux>=c.auxPeriod-1e-9){V3 am=V3::Zero(),wm=V3::Zero();int n=0;bool all=true;
    for(const auto& r:hist)if(r.t>=z.t-c.auxWindow){am+=r.a;wm+=r.w;n++;all=all&&r.stationary;}
    if(n&&all){am/=n;wm/=n;H3 H=H3::Zero();H.block<3,3>(0,12)=M3::Identity();update(wm-bg,H,c.rZaru,1,true);
     V3 u=R.transpose()*(c.g*V3::UnitZ());H.setZero();H.block<3,3>(0,6)=skew(u);H.block<3,3>(0,9)=M3::Identity();update(am-u-ba,H,c.rGravity,2,true);lastAux=z.t;}
   }
  }
  double frameDt=havePrev?z.t-prev.t:0.;
  prev=z;havePrev=true;Output o;o.initialized=true;o.t=z.t;o.stationary=stationary;o.score=score;o.p=p;o.v=v;o.ba=ba;o.bg=bg;o.lin=R*(z.a-ba)-c.g*V3::UnitZ();o.q=Eigen::Quaterniond(R).normalized();
  for(int i=0;i<15;i++)o.pdiag[i]=P.diagonal()[i];
  o.ahrsAccepted=ahrsAccepted_;o.ahrsFeedback=ahrsFeedback_;o.ahrsNormErr=ahrsNormErr_;o.ahrsAngleDeg=ahrsAngleDeg_;
  ahrsAccepted_=false;ahrsFeedback_.setZero();ahrsNormErr_=0;ahrsAngleDeg_=0;
  double pmax=P.diagonal().head<3>().maxCoeff();o.sigma=std::sqrt(std::max(0.,pmax));o.valid=!invalid&&p.allFinite()&&v.allFinite()&&R.allFinite()&&P.allFinite()&&P.diagonal().minCoeff()>=0&&o.sigma<c.posSigmaMax;
  for(int i=0;i<3;i++){o.accepted[i]=counts[i];o.rejected[i]=rejects[i];}
  o.ts_us=s.ts;o.dt=frameDt;o.obs=curObs;last=o;return o;
 }
};
} // namespace mpu
