#pragma once
#include "seeker_filter.h"
#include "radar_support_math.h"
namespace wt_radar_device {
using namespace wt_sensor;
// Pose is the current game device frame returned by 1436a3e90. Its production
// and scan-pattern selection remain the launcher sensor's responsibility.
struct ScanFrame {float quaternion[4],center[2],minimum[2],maximum[2];};
inline bool beam_wrap(float angle,float& out){
    // 1436adbc7..adc25 and corresponding elevation branch.
    float x;if(!radar_fmod(angle,6.2831854820251465f,x))return false;
    if(x>3.1415927410125732f)x+=-6.2831854820251465f;
    else if(x< -3.1415927410125732f)x+=6.2831854820251465f;
    out=x;return true;
}
inline void beam_half(float angle,float& s,float& c){
    // 143668cb5..8dce converts degrees back to radians before half-angle
    // evaluation. Preserve both multiplications at the conversion boundary.
    float v=(angle*57.2957763671875f)*.01745329238474369f;
    float half=v*.5f,bias=fvalue((fbits(half)&0x80000000u)|0x3f000000u);
    int n=int(v*.31830987334251404f+bias);
    float r=float(n)*-1.5707963705062866f+half,t=r*r;
    c=((-.0013602249091491103f*t+.04165669530630112f)*t+-.4999990165233612f)*t+1.f;
    s=((-.0001950727018993348f*t+.00833207555115223f)*t+-.16666652262210846f)*(t*r)+r;
    if(n&1){float temp=s;s=c;c=temp;}
    if(n&2)s=-s;
    if((n+1)&2)c=-c;
}
// Current sensor virtual +118, 1436ada53..addf3, after a bound device frame.
// A valid owner with no selected pattern does not request this service.
inline bool beam_clamp(const ScanFrame& scan,const float* incoming,float* out){
    if(!incoming||!out)return false;
    for(unsigned j=0;j<3;++j)if(!__builtin_isfinite(incoming[j]))return false;
    for(float q:scan.quaternion)if(!__builtin_isfinite(q))return false;
    float x=scan.quaternion[0],y=scan.quaternion[1],z=scan.quaternion[2],w=scan.quaternion[3];
    float nz=-2.f*w,xz=x*(z+z),yz=(z+z)*y,xy=(x+x)*y,ww=(w*w+w*w)+(-1.f);
    float local_z=(z*z+z*z+ww)*incoming[2]+((x*nz+yz)*incoming[1]+(xz-y*nz)*incoming[0]);
    float local_y=((yz-x*nz)*incoming[2]+(xy+nz*z)*incoming[0])+(y*y+y*y+ww)*incoming[1];
    float local_x=((y*nz+xz)*incoming[2]+(xy-nz*z)*incoming[1])+(x*x+x*x+ww)*incoming[0];
    if(!__builtin_isfinite(local_x)||!__builtin_isfinite(local_y)||!__builtin_isfinite(local_z))return false;
    float norm=__builtin_sqrtf(local_z*local_z+local_x*local_x);
    if(!__builtin_isfinite(norm))return false;
    float angles[2]={game_atan2(-local_z,local_x),game_atan2(local_y,norm)};
    for(unsigned i=0;i<2;++i){
        if(!__builtin_isfinite(scan.minimum[i])||!__builtin_isfinite(scan.maximum[i]))return false;
        float delta;if(!beam_wrap(angles[i]-scan.center[i],delta))return false;
        float limited=smin(smax(scan.minimum[i],delta),scan.maximum[i]);
        if(!beam_wrap(limited+scan.center[i],angles[i]))return false;
    }
    // 143668c80, zero roll case. The normalized product quaternion is
    // expanded to its first basis vector and then normalized again.
    float sa,ca,se,ce;
    beam_half(angles[0],sa,ca);beam_half(angles[1],se,ce);
    float a=sa*se+ca*0.f*ce,b=sa*ce+ca*0.f*se;
    float c=ca*se-sa*0.f*ce,d=ca*ce-sa*0.f*se;
    float qw=d*w-(a*x+(c*z+b*y)),qz=(b*x+(d*z+c*w))-a*y;
    float qy=(a*z+(d*y+b*w))-x*c,qx=(c*y+(a*w+d*x))-z*b;
    float length=__builtin_sqrtf((qw*qw+qz*qz)+(qy*qy+qx*qx));
    if(!__builtin_isfinite(length))return false;
    float scale=length>0.f?1.f/length:0.f;
    qx*=scale;qy*=scale;qz*=scale;qw*=scale;
    float rz=qx*qz-qw*qy;rz=rz+rz;
    float ry=qz*qw+qy*qx;ry=ry+ry;
    float rx=qw*qw+qx*qx;rx=(rx+rx)+(-1.f);
    float magnitude=__builtin_sqrtf((rz*rz+ry*ry)+rx*rx);
    float f=magnitude>4.e-19f?1.f/magnitude:0.f;
    out[0]=rx*f;out[1]=ry*f;out[2]=rz*f;return true;
}
}
