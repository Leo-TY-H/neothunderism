#pragma once
#include "ir_resolution.h"
#include "seeker_filter.h"

namespace wt_resolution {
// Only for resolved, finite IR samples in the no-surface scene. Offsets in
// the 2.63 state differ from the 2.61 observer. Keep a separate typed view.
struct History {
    float rejected_time; // +50
    float gap;           // +34
    float distance;      // +38
    unsigned association;// +54
    float widths[2];     // +2c, +30
};
struct Measurement {
    float strength,direction[3],extent[3];
    unsigned available,tracking,request_reseed;
};
struct ObserverLimits {float max_size_to_fov,reset_time;};

// 143df92aa..95bf, 143df8d2b..8d5c. The selected group's weighted sums
// arrive after optional solar processing. A missing upstream result must
// never look like a legitimate empty group.
inline bool finalize(const Loaded& p,const ObserverLimits& limits,const Aggregate& inside,
                     const Aggregate& outside,const float* quaternion,float dt,
                     History& h,Measurement& out){
    if(p.resolution!=1 || p.surface || !quaternion || !(dt>=1.e-5f) || !__builtin_isfinite(dt) ||
       !__builtin_isfinite(limits.max_size_to_fov) || !__builtin_isfinite(limits.reset_time))
        return false;
    for(unsigned k=0;k<4;++k)if(!__builtin_isfinite(quaternion[k]))return false;
    auto finite=[](const Aggregate& g){
        if(!__builtin_isfinite(g.signal)||!__builtin_isfinite(g.rejected)||!__builtin_isfinite(g.distance))return false;
        for(unsigned k=0;k<3;++k)
            if(!__builtin_isfinite(g.direction[k])||!__builtin_isfinite(g.extent[k]))return false;
        return true;
    };
    if(!finite(inside)||!finite(outside))return false;
    const Aggregate& chosen=inside.signal>1.f?inside:outside;
    Measurement m{};
    m.strength=wt_sensor::smax(outside.signal,inside.signal);
    bool rejecting=chosen.rejected>p.rejected_fraction*chosen.signal;
    h.rejected_time=rejecting?h.rejected_time+dt:0.f;
    float limit=((limits.max_size_to_fov+limits.max_size_to_fov)*chosen.distance)*p.sine;
    if((rejecting&&h.rejected_time>p.reaction)||!(chosen.signal>1.f)||
       chosen.extent[2]>=limit||chosen.extent[1]>=limit){
        m.direction[0]=1.f;
        if(h.gap>p.prolong){h.distance=-1.f;h.association=~0u;}
        out=m;return true;
    }
    const float x=quaternion[0],y=quaternion[1],z=quaternion[2],w=quaternion[3];
    float nx=-2.f*w*x,ny=-2.f*w*y,nz=-2.f*w*z;
    float xz=x*(z+z),yz=y*(z+z),xy=(x+x)*y;
    float ww=w*w+w*w-1.f,xx=x*x+x*x+ww,yy=y*y+y*y+ww,zz=z*z+z*z+ww;
    const auto* d=chosen.direction;
    m.direction[2]=zz*d[2]+((nx+yz)*d[1]+(xz-ny)*d[0]);
    m.direction[1]=((yz-nx)*d[2]+(xy+nz)*d[0])+yy*d[1];
    m.direction[0]=((ny+xz)*d[2]+(xy-nz)*d[1])+xx*d[0];
    float inv=1.f/chosen.signal;
    for(unsigned j=0;j<3;++j){
        m.direction[j]*=inv;
        m.extent[j]=chosen.extent[j]*inv;
    }
    wt_sensor::normalize3(m.direction,0);
    h.distance=chosen.distance*inv;
    h.association=~0u;
    m.available=1;
    out=m;return true;
}

// 143dfdb33..db8d, 143dfddfd..dec8, 143dfb850..b88f. Entry is the
// ordinary, unsuppressed mode-8 observation return. Exposes the reseed
// request, not a replacement for the 2.63 reseed or steering implementation.
inline void update_tracking(const Loaded& p,const ObserverLimits& limits,float dt,
                            History& h,Measurement& m){
    m.request_reseed=m.available && h.gap>limits.reset_time;
    h.gap=m.available?0.f:h.gap+dt;
    if(m.available){
        float inverse=__builtin_fabsf(h.distance)>3.99999987306209e-19f?1.f/h.distance:0.f;
        for(unsigned j=0;j<2;++j){
            float width=(m.extent[2-j]*inverse)*0.5f;
            h.widths[j]=wt_sensor::smin(wt_sensor::smax(width,p.gate_sine),p.sine);
        }
    }
    m.tracking=m.available || h.gap<p.prolong;
}
}
