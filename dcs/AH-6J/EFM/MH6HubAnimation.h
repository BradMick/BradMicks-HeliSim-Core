#pragma once
// Generated from the user's source geometry. Visual transforms only.
// This file does not feed values back into aerodynamics or engine simulation.
#include <cmath>
#include <cstddef>
#include <algorithm>
namespace MH6Hub {
static const double PI=3.1415926535897932384626433832795;
static const int BASE=600,COUNT=34,ARG_COUNT=COUNT*6+5,SPIN=BASE+COUNT*6,PEDAL=SPIN+1,STICK_PITCH=PEDAL+1,STICK_ROLL=PEDAL+2,COLLECTIVE=PEDAL+3;
struct V { double x,y,z; V operator+(V b)const{return{x+b.x,y+b.y,z+b.z};} V operator-(V b)const{return{x-b.x,y-b.y,z-b.z};} V operator*(double s)const{return{x*s,y*s,z*s};} };
inline double dot(V a,V b){return a.x*b.x+a.y*b.y+a.z*b.z;}
inline V cross(V a,V b){return{a.y*b.z-a.z*b.y,a.z*b.x-a.x*b.z,a.x*b.y-a.y*b.x};}
inline double length(V a){return std::sqrt(dot(a,a));}
inline V unit(V a){return a*(1.0/length(a));}
struct T { double a[4][4]; };
inline T identity(){T m={};for(int i=0;i<4;++i)m.a[i][i]=1;return m;}
inline T operator*(const T& a,const T& b){T m={};for(int i=0;i<4;++i)for(int j=0;j<4;++j)for(int k=0;k<4;++k)m.a[i][j]+=a.a[i][k]*b.a[k][j];return m;}
inline V direction(const T& m,V p){return{m.a[0][0]*p.x+m.a[0][1]*p.y+m.a[0][2]*p.z,m.a[1][0]*p.x+m.a[1][1]*p.y+m.a[1][2]*p.z,m.a[2][0]*p.x+m.a[2][1]*p.y+m.a[2][2]*p.z};}
inline V point(const T& m,V p){return direction(m,p)+V{m.a[0][3],m.a[1][3],m.a[2][3]};}
inline T translate(V p){T m=identity();m.a[0][3]=p.x;m.a[1][3]=p.y;m.a[2][3]=p.z;return m;}
inline T rotate(V a,double t){a=unit(a);double c=std::cos(t),s=std::sin(t),d=1-c;T m=identity();
 m.a[0][0]=c+a.x*a.x*d;m.a[0][1]=a.x*a.y*d-a.z*s;m.a[0][2]=a.x*a.z*d+a.y*s;
 m.a[1][0]=a.y*a.x*d+a.z*s;m.a[1][1]=c+a.y*a.y*d;m.a[1][2]=a.y*a.z*d-a.x*s;
 m.a[2][0]=a.z*a.x*d-a.y*s;m.a[2][1]=a.z*a.y*d+a.x*s;m.a[2][2]=c+a.z*a.z*d;return m;}
inline T around(V p,V a,double t){T m=rotate(a,t);V tr=p-direction(m,p);m.a[0][3]=tr.x;m.a[1][3]=tr.y;m.a[2][3]=tr.z;return m;}
inline double clip(double x,double lo,double hi){return x<lo?lo:(x>hi?hi:x);}
inline double wrap(double a){a=std::fmod(a+PI,2*PI);if(a<0)a+=2*PI;return a-PI;}
inline bool circle(V p,V axis,V u,V l,double len,double& angle){axis=unit(axis);V v=u-p,parallel=axis*dot(axis,v);v=v-parallel;V w=cross(axis,v),c=p+parallel-l;
 double aa=dot(c,v),bb=dot(c,w),dd=(len*len-dot(c,c)-dot(v,v))/2,r=std::hypot(aa,bb);
 if(r<1e-12||std::abs(dd)>r+1e-9)return false;
 double phase=std::atan2(bb,aa),beta=std::acos(clip(dd/r,-1,1)),a=wrap(phase+beta),b=wrap(phase-beta);angle=std::abs(a)<std::abs(b)?a:b;return true;}
inline T aim(V a,V b,V x,V y,const T& base){V v=unit(direction(base,b-a)),w=unit(y-x),q=cross(v,w);double c=dot(v,w);T delta=identity();
 double k[3][3]={{0,-q.z,q.y},{q.z,0,-q.x},{-q.y,q.x,0}};
 for(int i=0;i<3;++i)for(int j=0;j<3;++j){delta.a[i][j]+=k[i][j];for(int n=0;n<3;++n)delta.a[i][j]+=k[i][n]*k[n][j]/(1+c);}
 T r=delta*base;V tr=x-direction(r,a);r.a[0][3]=tr.x;r.a[1][3]=tr.y;r.a[2][3]=tr.z;return r;}
static const V O1={0.14693832397460938,0.42721256613731384,2.0337774753570557};
static const V O6={0.026532292366027832,0.33996698260307312,1.9591662883758545};
static const V O7={-0.11606353521347046,0.37125751376152039,1.9732682704925537};
static const V O8={-0.11479181051254272,0.33894607424736023,1.9150948524475098};
static const V O9={-0.051367342472076416,0.37713417410850525,1.9811522960662842};
static const V O10={0.091354072093963623,0.3294282853603363,1.8955368995666504};
static const V O11={0.091356456279754639,0.34584364295005798,1.9670493602752686};
static const V O12={0.028925955295562744,0.32566830515861511,1.8945839405059814};
static const V O13={-0.052016794681549072,0.34113988280296326,1.9165165424346924};
static const V O14={-0.01048576831817627,0.41352817416191101,1.9575972557067871};
static const V O15={-0.054027438163757324,0.48172196745872498,1.9994213581085205};
static const V O16={0.024033665657043457,0.52882784605026245,1.9553508758544922};
static const V O17={-0.012642204761505127,0.41167911887168884,2.040956974029541};
static const V O24={0.0049741268157958984,0.32420703768730164,2.3397493362426758};
static const V O46={0.14381027221679688,0.42655894160270691,1.966602087020874};
static const V AX46={-0.99999999999999711,7.5497901264043109e-08,0};
static const V TIP1={0.14688994798065463,1.2718208131457844,1.8844202818439098};
static const V AX14={-0.70416361934234284,0.71002430621058343,-0.0043682702379512009};
static const V AX15={-0.62743276414842786,-0.77867074328366614,-5.2082810263802773e-06};
static const V AX16={0.74738323675735607,-0.66439317983713131,5.6425865807094621e-08};
static const V TIP17={0.074033313049640448,0.49835466590764166,2.040956990905888};
static const V P={0.00070661300000000003,0.51575261400000005,2.1764028070000001};
static const V S={0.00070661300000000003,0.51575261400000005,2.120259404};
static const V PLO={0.16605526208877563,0.36677369475364685,2.1524782180786133};
static const V PHI={0.16605519526404816,0.36677372416107884,2.3305157497525215};
static const V CP={-0.00076267123222350998,0.51465964317321777,2.2652671337127686};
static const V CA={0.99896356231955086,0.045058081210866456,-0.0064475169970884183};
static const V SLO={-0.03345441073179245,0.67646932601928711,2.1525249481201172};
static const V SHI={-0.03190365806221962,0.66917145252227783,2.1860644817352295};
static const V UP[3]={{-0.11821317672729492,0.61585885286331177,2.1201827526092529},{0.11813020706176758,0.4148009717464447,2.1203360557556152},{0.10252385808265341,0.63722773557841594,2.1192337377210997}};
static const V LOW[3]={{-0.11815898609039099,0.61580097022820079,1.9607899900547006},{0.11818439770373762,0.41474308910592245,1.9609432782999034},{0.10257959365844727,0.63716822862625122,1.9553508758544922}};
static const double LEN[3]={0.15939278227635179,0.15939279717751306,0.16388288214795749};
static const T ALIGN={{{7.5462487814093038e-08,-0.99953097105026245,0.030623177066445351,0.51554131507873535},{1,7.5497901264043321e-08,0,0},{-2.3119854919428917e-09,0.030623177066445351,0.99953097105026245,-1.7324986457824707},{0,0,0,1}}};
static const T ALIGN_INV={{{7.5462495010289756e-08,0.99999999999999434,-2.3119857348168615e-09,-4.2909546071365893e-08},{-0.99953102996029342,7.5497898513454134e-08,0.030623178871304193,0.56835415757182139},{0.030623178871304366,-2.2389649797617424e-17,0.99953102996029908,1.7158986419165727},{0,0,0,1}}};
static const bool ROTATING[COUNT]={true,true,false,true,true,true,true,true,true,true,true,true,true,true,true,true,true,true,true,true,false,false,false,false,false,false,false,false,false,false,false,false,false,false};
static const int BLADES[5][3]={{3,4,5},{6,7,8},{9,10,11},{12,13,14},{15,16,17}};
inline void mixer(const double* a,T& c,T& f,T& y){c=around(O14,AX14,a[0]);f=c*around(O16,AX16,a[1]);y=c*around(O15,AX15,a[2]);}
inline void residual(const T& sw,const double* a,double* error){T c,f,y;mixer(a,c,f,y);for(int i=0;i<3;++i)error[i]=length(point(sw,UP[i])-point(i<2?y:f,LOW[i]))-LEN[i];}
inline bool linear3(double a[3][4],double* x){
 for(int k=0;k<3;++k){int p=k;for(int i=k+1;i<3;++i)if(std::abs(a[i][k])>std::abs(a[p][k]))p=i;
 if(std::abs(a[p][k])<1e-12)return false;if(p!=k)for(int j=k;j<4;++j)std::swap(a[k][j],a[p][j]);
 double d=a[k][k];for(int j=k;j<4;++j)a[k][j]/=d;
 for(int i=0;i<3;++i)if(i!=k){double r=a[i][k];for(int j=k;j<4;++j)a[i][j]-=r*a[k][j];}}
 for(int i=0;i<3;++i)x[i]=a[i][3];return true;}
inline bool lower(const T& sw,T& c,T& f,T& y){double a[3]={0,0,0};
 for(int it=0;it<24;++it){double e[3];residual(sw,a,e);if(std::max(std::abs(e[0]),std::max(std::abs(e[1]),std::abs(e[2])))<1e-10){mixer(a,c,f,y);return true;}
 double matrix[3][4]={};for(int k=0;k<3;++k){double next[3]={a[0],a[1],a[2]},r[3];next[k]+=1e-5;residual(sw,next,r);for(int i=0;i<3;++i)matrix[i][k]=(r[i]-e[i])/1e-5;}
 for(int i=0;i<3;++i)matrix[i][3]=-e[i];double d[3];if(!linear3(matrix,d))return false;
 double len=std::sqrt(d[0]*d[0]+d[1]*d[1]+d[2]*d[2]),scale=len>.2?.2/len:1;for(int i=0;i<3;++i)a[i]+=d[i]*scale;}
 return false;}
inline bool poses(double collective,double pitch,double roll,double phase,T* out,double pedal=0,double rpm=1){
 T rz=around(P,{0,0,1},-phase*2*PI);
 T sw=translate({0,0,.022*collective})*around(S,{1,0,0},PI/72*pitch)*around(S,{0,1,0},-PI/72*roll);
    out[0]=rz;
    out[1]=sw*rz;
    out[2]=sw;
 for(int i=0;i<5;++i){T rest=around(P,{0,0,1},i*2*PI/5);V bp=point(rest,O24),ba=direction(rest,{0,-1,0}),lo=point(rest,PLO),hi=point(rest,PHI);
 V p=point(rz,bp),a=direction(rz,ba),u=point(rz,hi),l=point(sw*rz,lo);double theta;
 double blend=clip((rpm-.1)/.8,0,1);blend=blend*blend*(3-2*blend);
 // User-requested visual coning: 0..2.5 degrees with collective, faded by rotor RPM.
 // Retain the existing cyclic flap term. This does not change flight forces.
 double cone=(2.5*PI/180)*clip(collective,0,1)*blend;
 double beta=std::atan(std::tan(PI/72)*(-pitch*a.y+roll*a.x))*blend+cone;
 T flap=around(p,cross(a,{0,0,1}),beta);V feather_axis=direction(flap,a),feather_upper=point(flap,u);
 if(!circle(p,feather_axis,feather_upper,l,length(PHI-PLO),theta))return false;
 T blade=around(p,feather_axis,theta)*flap*rz;V upper=point(blade,hi);
 out[BLADES[i][0]]=blade;out[BLADES[i][1]]=aim(lo,hi,l,upper,rz);out[BLADES[i][2]]=blade;}
 double theta;V l=point(sw*rz,SLO),p=point(rz,CP),a=direction(rz,CA),u=point(rz,SHI);
 if(!circle(p,a,u,l,length(SHI-SLO),theta))return false;T crank=around(p,a,theta)*rz;u=point(crank,SHI);
 out[18]=crank;out[19]=aim(SLO,SHI,l,u,crank);
 T c,f,y;if(!lower(sw,c,f,y))return false;
 out[20]=c;out[21]=f;out[22]=y;
 const int links[3]={23,24,25};for(int i=0;i<3;++i)out[links[i]]=aim(LOW[i],UP[i],point(i<2?y:f,LOW[i]),point(sw,UP[i]),i<2?y:f);
 V upper=point(f,TIP17);if(!circle(O14,AX14,O17,upper,length(TIP17-O17),theta))return false;
 T idler=around(O14,AX14,theta);out[26]=idler;out[27]=aim(O17,TIP17,point(idler,O17),upper,idler);
 out[28]=aim(O6,O12,point(y,O6),O12,y);
 out[29]=aim(O7,O8,point(c,O7),O8,c);
 out[30]=aim(O9,O13,point(idler,O9),O13,idler);
 T pedal_fork=around(O46,AX46,PI/12*clip(pedal,-1,1));
 out[31]=pedal_fork;
 out[32]=aim(O11,O10,point(pedal_fork,O11),O10,pedal_fork);
 out[33]=aim(O1,TIP1,point(pedal_fork,O1),TIP1,pedal_fork);
 return true;}
template<class Argument> bool animate(Argument* args,std::size_t size,double c,double p,double r,double phase,double pedal=0,double rpm=1){
 if(!args||size<=BASE)return false;
 c=std::isfinite(c)?clip(c,0,1):0;p=std::isfinite(p)?clip(p,-1,1):0;r=std::isfinite(r)?clip(r,-1,1):0;
 phase=std::isfinite(phase)?phase-std::floor(phase):0;
 pedal=std::isfinite(pedal)?clip(pedal,-1,1):0;rpm=std::isfinite(rpm)?clip(rpm,0,1.09):0;
 T out[COUNT];bool valid=poses(c,p,r,phase,out,pedal,rpm);if(!valid&&!poses(0,0,0,phase,out,pedal,rpm))return false;
 // Rotor phase is a separate fixed-axis animation. Every rotating mechanism
 // receives only a small articulation relative to that common rotor parent.
 T unspin=around(P,{0,0,1},phase*2*PI);
 for(int i=0;i<COUNT;++i){T local=(i==0)?identity():(ROTATING[i]?unspin*out[i]:out[i]);T m=ALIGN*local*ALIGN_INV;double ry=std::asin(clip(-m.a[2][0],-1,1));
 double rx=std::atan2(m.a[2][1],m.a[2][2]),rz=std::atan2(m.a[1][0],m.a[0][0]);
 double v[6]={m.a[0][3],m.a[1][3],m.a[2][3],rz/PI,ry/PI,rx/PI};
 for(int j=0;j<6;++j){std::size_t n=BASE+i*6+j;if(n<size)args[n].f=static_cast<float>(v[j]);}}
 if(SPIN<size)args[SPIN].f=static_cast<float>(phase);
 if(PEDAL<size)args[PEDAL].f=static_cast<float>(pedal);
 if(STICK_PITCH<size)args[STICK_PITCH].f=static_cast<float>(p);
 if(STICK_ROLL<size)args[STICK_ROLL].f=static_cast<float>(r);
 if(COLLECTIVE<size)args[COLLECTIVE].f=static_cast<float>(c);
 return valid;}
} // namespace MH6Hub
