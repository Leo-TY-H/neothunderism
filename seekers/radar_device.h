#pragma once
#include "ir_world_inertial.h"

// Current radar device endpoints. The owner provides real sensor descriptors,
// action parameters, and the existing pending/committed sequence. These
// routines do not infer a detection or choose a transmitter from a mode name.
namespace wt_radar_device {
using namespace wt_sensor;
struct TrackRow {unsigned char bytes[0x8c];};
struct DeviceEvent {unsigned char bytes[0xa8];};
struct Descriptor {unsigned char bytes[0x74];};
struct IlluminationState {
    unsigned char transceiver,padding[3];int transmitter;
    float deadline,last;
};
static_assert(sizeof(IlluminationState)==16,"radar+5594");
struct IlluminationCommand {unsigned char transceiver;int transmitter,configured;};
inline void select_illumination(IlluminationState& state,const IlluminationCommand& cmd){
    // 1436b3bf7..3c26 and 1436b3cd0..e3
    if(cmd.transceiver==1&&cmd.configured>=0){state.transceiver=0;state.transmitter=cmd.configured;}
    else {state.transceiver=cmd.transceiver;state.transmitter=cmd.transmitter;}
}
inline void arm_illumination(IlluminationState& state,float now,float timeout){
    // 1436b1586..15a9
    state.deadline=timeout+now;state.last=now;
}
inline void check_illumination(IlluminationState& state,float now,float maximum_pause,
                               const IlluminationCommand& command){
    // 1436b1a66..1abb, 1436b3d37..4a, 1436b3f89..a5.
    if(now-state.last>=maximum_pause||now>=state.deadline){
        state.transceiver=0;state.transmitter=-1;return;
    }
    select_illumination(state,command);state.last=now;
}
struct Device {
    TrackRow* tracks;
    unsigned count;
    int weapon_targets_max;
    DeviceEvent* events;
    unsigned event_count,event_capacity;

    // Sensor virtual +120 at 1436ade50..adf73. A nonzero tag marks every
    // matching track. Competition counts only other marked targets and
    // demotes the lowest unsigned tag if the signed capacity test succeeds.
    bool notify(unsigned char tag,bool semi){
        if(tag&&count&&!tracks)return false;
        if(semi&&event_count<128&&(!events||event_count>=event_capacity))return false;
        if(tag){
            unsigned other=0;TrackRow* first=nullptr;
            for(unsigned i=0;i<count;++i){
                auto& track=tracks[i];
                if(track.bytes[0x88]==tag){track.bytes[0x89]=1;continue;}
                if(track.bytes[0x89]!=1)continue;
                ++other;
                if(!first||track.bytes[0x88]<first->bytes[0x88])first=&track;
            }
            if(first&&int(other)>=weapon_targets_max)first->bytes[0x89]=0;
        }
        if(semi&&event_count<128){
            auto& row=events[event_count++];row={};row.bytes[0]=0x12;
        }
        return true;
    }
    static unsigned assign(void* ptr,unsigned char tag,bool semi){
        return ptr&&static_cast<Device*>(ptr)->notify(tag,semi)?0:2;
    }
};
inline void descriptor_flags(Descriptor& out,const TrackRow& src,const IlluminationState& beam,
                             unsigned index,int selected_index,unsigned fallback_id){
    // 1436aa4b5..4ef and 1436aa7f0..818.
    __builtin_memcpy(out.bytes+0x6c,src.bytes+0x64,4);
    out.bytes[0x70]=selected_index<0 ? ir_nav_word(out.bytes,0x44)==fallback_id : index==unsigned(selected_index);
    out.bytes[0x71]=unsigned(beam.transmitter>=0)|beam.transceiver;
    out.bytes[0x72]=src.bytes[0x88];out.bytes[0x73]=src.bytes[0x89];
}
inline bool admit_descriptor(const Descriptor& d){
    const auto* x=d.bytes;
    return (x[0x70]||x[0x73])&&x[0xc]==1&&(!(x[0x40]&0x10)||x[0x70]||!x[0x71]);
}
struct RowSpan {unsigned count;IrWorldDesignation data[8];};
struct DescriptorServices {
    void* context;
    bool (*position)(void*,float,double*);                  // 140e4bf40
    bool (*source_type)(void*,unsigned,unsigned char&);     // sensor virtual+40
};
// 140d8987b..89bb7. Append in descriptor order up to the native eight-row
// bound, retaining any earlier point row and bytes not written by the builder.
inline bool append_descriptors(RowSpan& pending,const Descriptor* rows,unsigned count,
                               const DescriptorServices& services){
    if(pending.count>8||(count&&!rows))return false;
    auto next=pending;
    for(unsigned j=0;j<count&&next.count<8;++j){
        if(!admit_descriptor(rows[j]))continue;
        const auto* x=rows[j].bytes;auto* p=next.data[next.count++].bytes;
        float time=ir_nav_float(x,0x38);double origin[3];
        if(!services.position||!services.source_type||
           !services.position(services.context,time,origin)||
           !services.source_type(services.context,ir_nav_word(x,0x48),p[0]))return false;
        p[1]=p[2]=0;__builtin_memset(p+4,0,12);p[0x10]=x[0x1c];p[0x30]=x[0x24];
        for(unsigned k=0;k<3;++k){
            float d=ir_nav_float(x,0x10+4*k),rate=ir_nav_float(x,0x4c+4*k),v=rate;
            if(p[0x10]==1){
                float range=ir_nav_float(x,0x20);
                float point=d*range+float(origin[k]);
                __builtin_memcpy(p+0x18+4*k,&point,4);__builtin_memset(p+0x24+4*k,0,4);
                v=rate*range+ir_nav_float(x,0x64)*d;
            }else{
                __builtin_memcpy(p+0x24+4*k,&d,4);__builtin_memset(p+0x18+4*k,0,4);
                if(p[0x30]==1)v=rate-d*ir_nav_float(x,0x28);
            }
            __builtin_memcpy(p+0x34+4*k,&v,4);
        }
        __builtin_memcpy(p+0x14,&time,4);p[0x40]=0;
        float sentinel=-1.f;__builtin_memcpy(p+0x44,&sentinel,4);
        p[0x48]=x[0x71];p[0x49]=x[0x70];p[0x4a]=x[0x72];
        __builtin_memcpy(p+0x4c,x+0x44,4);
    }
    pending=next;return true;
}
inline bool committed_rows(const RowSpan& committed,unsigned flags16b0,IrInertialView& view){
    // 140dff501..55c. A zero mask intentionally suppresses published rows.
    if(committed.count>8)return false;
    view.records=(flags16b0&4)?committed.data:nullptr;
    view.count=(flags16b0&4)?committed.count:0;
    return true;
}
}
