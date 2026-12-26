#pragma once
#include "../countermeasures/cm_attachment_math.h"

// The settings of a head with targetsResolution, as the game loads them (2.63.0.15).
namespace wt_resolution {
enum class Variant : unsigned { original=1, block_ii=2 };
enum class Status : unsigned { ok, wrong_build, wrong_variant, malformed, unsupported };
struct Authored {
    unsigned build,variant,has_variant_fields;
    char lock_mode[12];
    float warmup,work,designation_error,launch_degrees[2];
    unsigned inertial,mandatory,reacquire,uncage;
    float drift;
    unsigned gnss,datalink;
    float fov_degrees,gate_degrees;
    unsigned reject_mask;
    float prolong;
    unsigned surface,resolution;
};
struct Loaded {
    float warmup,acquire,work,designation_error;
    unsigned mode;
    float launch[2];
    unsigned inertial,mandatory,reacquire,uncage;
    float drift;
    unsigned channels,gnss,datalink,reconnect,keep_last,indicate;
    float cosine,sine,half_angle,gate_sine,transparency;
    unsigned reject_mask;
    float rejected_fraction,reaction,prolong;
    unsigned surface,resolution;
};
static_assert(sizeof(Authored)==96 && sizeof(Loaded)==116,"typed layout");
constexpr unsigned build_2_63_0_15=0x023f000f;
constexpr bool flight_supported=false;

// Only the pinned direct-field branches of 143ccd430, 14536bb60 and
// 143df4c60. The ordering and absence of optional settings are verified
// before this typed conversion. Never promote profile loading to launch.
inline Status load(const Authored& a, Variant expected, Loaded& out) {
    if(a.build!=build_2_63_0_15)return Status::wrong_build;
    if((expected!=Variant::original && expected!=Variant::block_ii) ||
       a.variant!=unsigned(expected))return Status::wrong_variant;
    const bool block=expected==Variant::block_ii;
    if(a.has_variant_fields!=unsigned(block) || a.datalink!=unsigned(block) || a.gnss!=0 ||
       a.inertial!=1 || a.mandatory!=1 || a.reacquire!=1 || a.uncage!=1 ||
       a.resolution!=1 || a.surface!=0)return Status::unsupported;
    const char both[12]="LOAL+LOBL";
    for(unsigned j=0;j<12;++j)if(a.lock_mode[j]!=both[j])return Status::unsupported;
    float values[]={a.warmup,a.work,a.designation_error,a.launch_degrees[0],
                    a.launch_degrees[1],a.drift,a.fov_degrees,a.gate_degrees,a.prolong};
    for(float x:values)if(!__builtin_isfinite(x))return Status::malformed;
    if(!block && (a.launch_degrees[0]!=0 || a.launch_degrees[1]!=0 || a.designation_error!=0))
        return Status::malformed;
    Loaded v{};
    v.warmup=a.warmup;
    v.acquire=v.work=a.work; // 143ccd4a9 uses the work time as the acquisition default
    v.designation_error=block?a.designation_error:0.f;
    v.mode=2; // 143ccd597..5b7
    constexpr float radians=0x1.1df46ap-6f; // 14722f638
    for(unsigned j=0;j<2;++j)v.launch[j]=(block?a.launch_degrees[j]:90.f)*radians;
    v.inertial=a.inertial;v.mandatory=a.mandatory;
    v.reacquire=a.reacquire;v.uncage=a.uncage;
    v.drift=a.drift;
    v.gnss=block?a.gnss:unsigned(__builtin_fabsf(a.drift)<3.99999987306209e-19f);
    v.datalink=block?a.datalink:0;
    v.channels=32;v.reconnect=0;v.keep_last=0;v.indicate=1; // 14536bbd2..bc42
    constexpr float half=0x1.1df46ap-7f; // 14722f7c8
    v.half_angle=a.fov_degrees*half;
    if(!wt_sensor::cm_attachment_cosine(v.half_angle,false,v.cosine) ||
       !wt_sensor::release_sine(v.half_angle,false,v.sine) ||
       !wt_sensor::release_sine(a.gate_degrees*half,false,v.gate_sine))return Status::unsupported;
    v.transparency=0.f;v.reject_mask=a.reject_mask;
    v.rejected_fraction=0.001f;v.reaction=0.f; // 143df555b..5598
    v.prolong=a.prolong;v.surface=a.surface;v.resolution=a.resolution;
    out=v;return Status::ok;
}
}
