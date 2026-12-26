#pragma once
#include "ir_resolution_profile.h"

namespace wt_resolution {
// 2.63.0.15, 143df706b..7a1a and 143df80b2..8230. Outside-gate
// targetsResolution branch of one query. The caller owns the inside-gate
// accumulator, final aggregate rejection, and sensor history.
struct Frame {
    float forward[3], horizontal[3], vertical[3], widths[2];
};
struct Candidate {
    float direction[3],distance,extent[3],signal;
    unsigned mask;
    unsigned long long source; // opaque registry token, distinct from sensor ID
};
struct Member {float forward,horizontal,vertical,extent[3];};
struct Aggregate {float direction[3],signal,rejected,distance,extent[3];};
struct Report {unsigned long long source;float inside,outside;};
struct Group {
    Member* members;
    unsigned count,capacity;
    Aggregate sum;
    Report* reports;
    unsigned report_count,report_capacity;
};
static_assert(sizeof(Member)==24 && sizeof(Aggregate)==36 && sizeof(Report)==16);
enum class Placement { inside, grouped, missing_storage, unsupported };
inline float projection(const float* d,const float* row){
    return d[2]*row[2]+(d[1]*row[1]+d[0]*row[0]);
}
// Chooses the first group with the smallest squared offset of its weighted
// mean. Preserve the native low-signal reciprocal guard and the initial
// distance word 4efffeab. A selected group can still fail later gates.
inline unsigned nearest(const Frame& frame,const Group* groups,unsigned count){
    unsigned choice=~0u;
    float best=2147440000.f;
    for(unsigned j=0;j<count;++j){
        const auto& a=groups[j].sum;
        float inv=__builtin_fabsf(a.signal)>3.99999987306209e-19f?1.f/a.signal:0.f;
        float d[3];
        for(unsigned k=0;k<3;++k)d[k]=a.direction[k]*inv;
        float h=projection(d,frame.horizontal),v=projection(d,frame.vertical);
        float squared=v*v+h*h;
        if(squared<best){best=squared;choice=j;}
    }
    return choice;
}
inline bool overlaps(float original,float current,float firstExtent,float nextExtent,float gate){
    // -0.5 is the signed scale at 14722d970. Equality misses.
    return ((firstExtent+nextExtent)*-0.5f + __builtin_fabsf(original-current))<gate;
}

// Storage.reserve chooses backing capacity without changing order or model
// state. It must leave existing groups and their member/report spans intact.
template<class Storage>
inline Placement place(const Loaded& profile,const Frame& frame,const Candidate& c,
                       bool collect,Storage& storage,unsigned& selected){
    if(profile.resolution!=1||profile.surface||!c.source||!__builtin_isfinite(c.distance)||
       !__builtin_isfinite(c.signal))return Placement::unsupported;
    for(unsigned j=0;j<3;++j)if(!__builtin_isfinite(c.direction[j])||!__builtin_isfinite(c.extent[j]))
        return Placement::unsupported;
    float h=projection(c.direction,frame.horizontal),v=projection(c.direction,frame.vertical);
    if(__builtin_fabsf(v)<frame.widths[0] && __builtin_fabsf(h)<frame.widths[1])return Placement::inside;
    float inverse=__builtin_fabsf(c.distance)>3.99999987306209e-19f?1.f/c.distance:0.f;
    Member member{projection(c.direction,frame.forward),h,v,
                  {c.extent[0]*inverse,c.extent[1]*inverse,c.extent[2]*inverse}};
    unsigned index=0;
    for(;index<storage.count;++index){
        const auto& g=storage.groups[index];
        if(g.count>g.capacity || (g.count&&!g.members))return Placement::missing_storage;
        bool found=false;
        for(unsigned j=0;j<g.count;++j){
            const auto& m=g.members[j];
            if(overlaps(m.horizontal,h,m.extent[1],member.extent[1],profile.gate_sine) &&
               overlaps(m.vertical,v,m.extent[2],member.extent[2],profile.gate_sine)){
                found=true;break;
            }
        }
        if(found)break;
    }
    if(!storage.reserve(index,collect))return Placement::missing_storage;
    auto& g=storage.groups[index];
    if(!g.members || g.count>=g.capacity || (collect&&(!g.reports||g.report_count>=g.report_capacity)))
        return Placement::missing_storage;
    if(index==storage.count)++storage.count;
    g.members[g.count++]=member;
    if(collect)g.reports[g.report_count++]={c.source,0.f,c.signal};
    auto& a=g.sum;
    for(unsigned j=0;j<3;++j)a.direction[j]=c.direction[j]*c.signal+a.direction[j];
    a.signal+=c.signal;
    if(profile.reject_mask&c.mask)a.rejected+=c.signal;
    a.distance=c.distance*c.signal+a.distance;
    for(unsigned j=0;j<3;++j)a.extent[j]=c.extent[j]*c.signal+a.extent[j];
    selected=index;
    return Placement::grouped;
}
}
