/* Host-only four wheel experiment. SI except rotor rpm, command units and ms. */
#include <stdio.h>
#include <math.h>
#include "host.h"
#include "PID.h"
#include "brake.h"
#include "supervisor.h"
#include "budget.h"
#define FOUR for(int i=0;i<4;i++)
#define PI 3.141592653589793
static const double tx[]={-.7071067811865475,-.7071067811865475,.7071067811865475,.7071067811865475};
static const double ty[]={.7071067811865475,-.7071067811865475,-.7071067811865475,.7071067811865475};
static const double nullvec[]={1,-1,1,-1};
#ifdef TEST_EQUAL
static const float kp[]={10,10,10,10},ki[]={.4f,.4f,.4f,.4f};
#else
static const float kp[]={10,11.2f,12,11},ki[]={.4f,.4f,.6f,.5f};
#endif
typedef struct {
 double mass,iz,r,d,gear,inertia,mu[4],weight[4],creep,lag,kt,R,eta,bus,cap,sink,grip,draw;
 int sub,delay;
} Params;
static Params c;
static double clip(double v,double a,double b){return fmax(a,fmin(b,v));}
static double torque(double a){return clip(c.kt*a,-4.5,4.5);}
static double omega(double rpm){return rpm*(2*PI/60)/c.gear;}
static double rotor(double w){return w*(60/(2*PI))*c.gear;}
static double current(double u){return clip(u*20/16384,-20,20);}
static void power(double a,double w,double *draw,double *sink){
 double p=torque(a)*w;
 *draw+=c.R*a*a+fmax(0,p)/c.eta;
 *sink+=fmax(0,-p);
}
/* Resolve the redundant force component while preserving the requested
   wrench where possible. Otherwise project onto per-wheel intervals. */
static void allocate(double u[],double measured[],double age[],int share){
 double lo[4],hi[4],orig[4],limit=c.grip*c.mass*9.80665*.25*c.r/c.kt*819.2;
 FOUR {
  orig[i]=u[i];
  double cap=age[i]>1.5?0:fmin(10000,limit);
  lo[i]=measured[i]>10?-cap:0;
  hi[i]=measured[i]<-10?cap:0;
  u[i]=clip(orig[i],lo[i],hi[i]);
 }
 if(!share)return;
 /* Projected descent for ||B(u-orig)||^2+0.08||u||^2,
    B rows tx,ty,-0.5. Largest eigenvalue of B'B is 2. */
 for(int k=0;k<18;k++){
  double x=0,y=0,z=0;
  FOUR {double e=u[i]-orig[i];x+=tx[i]*e;y+=ty[i]*e;z+=e*.5;}
  FOUR u[i]=clip(u[i]-.46*(tx[i]*x+ty[i]*y+.5*z+.08*u[i]),lo[i],hi[i]);
 }
}
static double restrict_power(double u[],double meas[]){
 double low=0,high=1;
 for(int k=0;k<22;k++){
  double f=k?(.5*(low+high)):1,p=c.draw,s=0;
  FOUR power(current(f*u[i]),omega(meas[i]),&p,&s);
  if(p<=c.cap && s<=c.sink){low=f;if(k==0)break;}else high=f;
 }
 FOUR u[i]*=low;
 return low;
}
static int selftest(void){
 Pid_Typedef spin={0};
 PID_Init(&spin,8,.5f,.1f,15600,0,10);
 spin.SetPoint=-20000;
 for(int k=0;k<900;k++){
  spin.ActualValue=(k<300?10*k:3000);
  if(fabsf(-.2f*PID_Calc(&spin)-3120)>1e-3f)return 12;
 }
 c.gear=3591./187;c.mass=16;c.r=.082;c.grip=.45;c.kt=.3;c.R=.194;c.eta=.85;c.cap=80;c.sink=100;
 if(fabs(rotor(omega(1234))-1234)>1e-8||current(16384)!=20||current(-16384)!=-20)return 3;
 double x=0,y=0,z=0;
 FOUR {x+=nullvec[i]*tx[i];y+=nullvec[i]*ty[i];z+=nullvec[i];}
 if(fabs(x)+fabs(y)+fabs(z)>1e-9)return 4;
 double u[]={-9000,-9000,-9000,-9000},v[]={2000,2000,2000,2000},a[]={7,0,0,0};
 allocate(u,v,a,1);if(u[0]!=0)return 5;
 FOUR {if(u[i]>0||fabs(u[i])>10000)return 6;u[i]=10000;}
 restrict_power(u,v);double p=0,s=0;FOUR power(current(u[i]),omega(v[i]),&p,&s);
 if(p>80.00001||p<79.99)return 7;
 return 0;
}
int main(int argc,char **argv){
 if(argc==1)return selftest();
 int mode=atoi(argv[1]);
 if(mode<0||mode>8)return 2;
 double *params[]={&c.mass,&c.iz,&c.r,&c.d,&c.gear,&c.inertia,&c.mu[0],&c.mu[1],&c.mu[2],&c.mu[3],
 &c.weight[0],&c.weight[1],&c.weight[2],&c.weight[3],&c.creep,&c.lag,&c.kt,&c.R,&c.eta,&c.bus,&c.cap,&c.sink,&c.grip,&c.draw};
 for(unsigned j=0;j<sizeof(params)/sizeof(*params);j++)
  if(scanf("%lf",params[j])!=1||!isfinite(*params[j])||*params[j]<=0)return 8;
 if(scanf("%d%d",&c.sub,&c.delay)!=2||c.sub<1||c.sub>64||c.delay<0||c.delay>1||c.eta>1||c.cap<=c.draw)return 9;
 double total=0;FOUR total+=c.weight[i];if(fabs(total-1)>1e-6)return 10;
 Pid_Typedef p[4]={0}; Brake b[4]={0}; Supervisor super[4]={0};Budget q[4]={0};
 FOUR PID_Init(&p[i],kp[i],ki[i],0,10000,2000,10);
 double vx=0,vy=0,yaw=0,wz=0,x=0,y=0,w[4]={0},amp[4]={0},last[4]={0},meas[4]={0},age[4]={0};
 double ref[4],noise[4],dist[3];int mask,stop;
 const double dt=.001;
 while(scanf("%lf%lf%lf%lf%lf%lf%lf%lf%lf%lf%lf%d%d",&ref[0],&ref[1],&ref[2],&ref[3],
 &noise[0],&noise[1],&noise[2],&noise[3],&dist[0],&dist[1],&dist[2],&mask,&stop)==13){
  if(mask<0||mask>15||stop<0||stop>1)return 11;
  double u[4],raw[4],scale=1;int park=stop;
  FOUR if(ref[i]!=0)park=0;
  FOUR {
   if(mask&(1<<i))age[i]+=1;else{age[i]=0;meas[i]=round(rotor(w[i])+noise[i]);}
   int enhanced=mode!=0;
   p[i].IMax=park&&enhanced?0:2000;
   p[i].SetPoint=ref[i];p[i].ActualValue=meas[i];
   PID_Calc(&p[i]);raw[i]=PID_Calc(&p[i]);
   u[i]=raw[i];
   if(park&&enhanced){
    u[i]=mode==1?supervise(super+i,b+i,23,meas[i],age[i]*.001,dt,kp[i]):
     stop5(q+i,super+i,b+i,27,meas[i],age[i]*.001,dt,kp[i]);
   }else if(enhanced){
    b[i]=(Brake){0};
    if(mode==1)u[i]=handover(super+i,23,raw[i],last[i],ref[i],meas[i],dt);
    else u[i]=start5(q+i,super+i,p+i,27,raw[i],last[i],ref[i],meas[i],dt);
   }
  }
  if(park&&(mode==3||mode==4||mode==6||mode==7))allocate(u,meas,age,mode!=3);
  if(mode==7||(park&&(mode==5||mode==6)))scale=restrict_power(u,meas);
  if(mode==8){FOUR u[i]=ref[i];} /* open-loop command replay */
  double pred=c.draw,absorb=0;
  FOUR {
   u[i]=trunc(clip(u[i],-10000,10000));
   power(current(u[i]),omega(meas[i]),&pred,&absorb);
  }
  printf("%.10g %.10g %.10g %.10g %.10g %.10g %.10g %.10g %.10g",x,y,yaw,vx,vy,wz,scale,pred,absorb);
  FOUR printf(" %.10g %.10g %.10g %.10g %.10g %.10g",rotor(w[i]),meas[i],age[i],raw[i],u[i],amp[i]);
  double h=dt/c.sub,P=0,S=0,slipE=0,peak=0,peakS=0,maxSlip=0,traction[4]={0},slips[4]={0},sq=0;
  for(int k=0;k<c.sub;k++){
   double fx=dist[0],fy=dist[1],mz=dist[2],draw=c.draw,sink=0;
   FOUR {
    double request=current(c.delay?last[i]:u[i]);
    /* Simplified voltage headroom, motoring quadrant only. */
    if(request*w[i]>0)request=copysign(fmin(fabs(request),fmax(0,(c.bus-fabs(w[i])*60/(2*PI)/24.48)/c.R)),request);
    amp[i]+=(1-exp(-h/c.lag))*(request-amp[i]);
    double contact=tx[i]*vx+ty[i]*vy-c.d*wz;
    double slip=c.r*w[i]-contact;
    double f=c.mu[i]*c.mass*9.80665*c.weight[i]*tanh(slip/c.creep);
    fx+=tx[i]*f;fy+=ty[i]*f;mz-=c.d*f;
    power(amp[i],w[i],&draw,&sink);
    sq+=amp[i]*amp[i]/c.sub;
    slipE+=slip*f*h;
    maxSlip=fmax(maxSlip,fabs(slip));
    traction[i]+=f/c.sub;slips[i]+=slip/c.sub;
    w[i]+=h*(torque(amp[i])-f*c.r-.0015*w[i])/c.inertia;
   }
   double ax=fx/c.mass+wz*vy,ay=fy/c.mass-wz*vx;
   x+=h*(cos(yaw)*vx-sin(yaw)*vy);y+=h*(sin(yaw)*vx+cos(yaw)*vy);
   yaw+=wz*h;vx+=ax*h;vy+=ay*h;wz+=mz*h/c.iz;
   P+=draw/c.sub;S+=sink/c.sub;peak=fmax(peak,draw);peakS=fmax(peakS,sink);
  }
  FOUR {last[i]=u[i];printf(" %.10g %.10g",slips[i],traction[i]);}
  printf(" %.10g %.10g %.10g %.10g %.10g %.10g %.10g\n",P,S,peak,peakS,slipE,maxSlip,sq);
 }
 return 0;
}
