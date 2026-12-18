#pragma once
// ETHCTL v2. C++17. No packed struct casts, heap allocation or I/O.
#include <array>
#include <cmath>
#include <cstdint>
#include <cstddef>
#include <stdexcept>
#include <optional>
#include <algorithm>
namespace q5 {
using std::uint8_t;
using std::uint16_t;
using std::uint32_t;
using std::size_t;
using Slot = std::array<uint8_t,8>;
using Frame = std::array<uint8_t,114>;

inline uint16_t le16(const uint8_t* p) { return uint16_t(p[0] | (p[1]<<8)); }
inline uint32_t le32(const uint8_t* p) { return le16(p) | (uint32_t(le16(p+2))<<16); }
inline int signed16(const uint8_t* p) {
    int x=le16(p);
    return x>=32768 ? x-65536 : x;
}
inline void put16(uint8_t* p, uint16_t x) { p[0]=uint8_t(x); p[1]=uint8_t(x>>8); }
inline void put32(uint8_t* p, uint32_t x) { put16(p,uint16_t(x)); put16(p+2,uint16_t(x>>16)); }
inline uint16_t crc16(const uint8_t* p, size_t n) {
    uint16_t c=0xffff;
    while (n--) {
        c ^= *p++;
        for (int k=0;k<8;k++) c=uint16_t((c>>1)^((c&1)?0xa001:0));
    }
    return c;
}
// Match Python round(rpm*32), including half-way ties to even.
inline int quantize(double rpm) {
    if (!std::isfinite(rpm) || std::abs(rpm)>160) throw std::invalid_argument("RPM outside +/-160");
    const double x=std::abs(rpm)*32;
    int n=int(x);
    if (x-n>0.5 || (x-n==0.5 && (n&1))) ++n;
    return rpm<0 ? -n : n;
}
inline Slot speed(int id,double rpm) {
    const int q=quantize(rpm);
    if (id<1 || id>8) throw std::invalid_argument("wheel ID must be 1..8");
    const auto bits=uint16_t(q);
    return {51,uint8_t(id),0,0,uint8_t(bits>>8),uint8_t(bits),
            uint8_t(q?0x51:0),uint8_t(q?0x35:0)};
}
inline Slot steer14(int id,uint16_t raw,uint16_t kp,uint16_t kd) {
    if (id<1 || id>8) throw std::invalid_argument("steering ID must be 1..8");
    return {14,uint8_t(id),uint8_t(raw>>8),uint8_t(raw),uint8_t(kp>>8),uint8_t(kp),
            uint8_t(kd>>8),uint8_t(kd)};
}
namespace detail {
template<size_t N>
inline Frame command(uint16_t seq,uint32_t us,const std::array<Slot,N>& slots,bool active) {
    static_assert(N>=1 && N<=10);
    Frame b{};
    put16(&b[0],0x4355); b[2]=2; b[3]=1;
    put16(&b[4],seq); put16(&b[6],96); put32(&b[8],us);
    b[12]=uint8_t(active); put16(&b[14],1);
    put16(&b[16],1); put16(&b[18],6); // vx, vy, wz = 0
    put16(&b[26],2); put16(&b[28],82);
    b[30]=uint8_t(seq); b[31]=uint8_t(N);
    for(size_t i=0;i<N;i++) std::copy(slots[i].begin(),slots[i].end(),b.begin()+32+8*i);
    put16(&b[112],crc16(b.data(),112));
    return b;
}
}
// Supply steering commands from the existing calibrated planner, in ID 3,2 order.
inline Frame pair(uint16_t seq,uint32_t us,Slot s3,Slot s2,double rpm3,double rpm2) {
    for(const auto& s : {s3,s2}) {
        const int v=(s[4]<<8)|s[5];
        if ((s[0]!=14 && s[0]!=19) || (s[0]==19 && (v<1857 || v>2239)))
            throw std::invalid_argument("invalid steering slot");
    }
    if(s3[1]!=3 || s2[1]!=2) throw std::invalid_argument("expected steering IDs 3,2");
    return detail::command(seq,us,std::array<Slot,4>{s3,s2,speed(3,rpm3),speed(2,rpm2)},true);
}
inline Frame stop(uint16_t seq,uint32_t us) {
    return detail::command(seq,us,std::array<Slot,2>{speed(3,0),speed(2,0)},false);
}
inline Frame emergency(uint16_t seq,uint32_t us) {
    return detail::command(seq,us,std::array<Slot,1>{Slot{60}},false);
}

struct Wheel {
    bool online=false, tagged=false;
    uint8_t fault=0;
    uint16_t age_ms=0xffff;
    std::optional<uint16_t> position;
    double measured=0, target=0; // only consume when valid()
    bool valid() const { return online && tagged && !fault && age_ms<=50; }
};
struct Feedback {
    uint16_t seq=0;
    uint32_t uptime_ms=0, echoed_us=0;
    uint8_t status=0;
    std::array<Wheel,9> wheel{}; // direct ID index, 0 unused
    bool pair_valid() const { return wheel[2].valid() && wheel[3].valid(); }
};
// A successful parse does not authorize motion. Also check system status,
// source, session, host arrival age, steering health, zero and interlocks.
inline std::optional<Feedback> parse(const uint8_t* p,size_t n) {
    if (!p || n<18 || n>2048 || le16(p)!=0x4355 || p[2]!=2 || p[3]!=0x81 ||
        !(le16(p+14)&1) || n!=size_t(le16(p+6))+18 ||
        crc16(p,n-2)!=le16(p+n-2)) return {};
    Feedback f;
    f.seq=le16(p+4); f.echoed_us=le32(p+8);
    uint32_t seen=0;
    const size_t end=n-2;
    for (size_t i=16;i<end;) {
        if (end-i<4) return {};
        unsigned type=le16(p+i), len=le16(p+i+2);
        i+=4;
        if (len>end-i) return {};
        const auto* v=p+i;
        i+=len;
        if (type<0x1001 || type>0x101b) continue;
        uint32_t bit=uint32_t(1)<<(type-0x1001);
        if (seen&bit) return {};
        seen|=bit;
        constexpr unsigned base[]={6,28,6,26,4,16,20,16};
        if(type<=0x1008 && len!=base[type-0x1001]) return {};
        switch(type) {
        case 0x1005: f.status=v[0]; break;
        case 0x1006: f.uptime_ms=le32(v+12); break;
        case 0x1011:
            if (len!=66) return {};
            for(int k=0;k<8;k++) {
                f.wheel[k+1].online=(v[0]&(1<<k))!=0;
                f.wheel[k+1].fault=v[50+k];
            }
            break;
        case 0x1014:
            if (len!=106) return {};
            for(int k=0;k<8;k++) f.wheel[k+1].age_ms=le16(v+16+2*k);
            break;
        case 0x1018:
            if (len!=16) return {};
            for(int k=0;k<8;k++) f.wheel[k+1].position=le16(v+2*k)&0x7fff;
            break;
        case 0x101a:
        case 0x101b: {
            constexpr int ids[]={2,3,1,4,5,6,7,8};
            const int count=type==0x101a ? 2 : 6;
            if (len!=unsigned(2+4*count)) return {};
            for(int k=0;k<count;k++) {
                int id=ids[(type==0x101a?0:2)+k];
                Wheel& w=f.wheel[id];
                w.tagged=(le16(v)&(1<<id))!=0;
                w.measured=signed16(v+2+2*k)/32.0;
                w.target=signed16(v+2+2*count+2*k)/32.0;
            }
            break;
        }
        default: break;
        }
    }
    constexpr uint32_t required=0xffu|(1u<<16)|(1u<<19)|(1u<<25);
    if ((seen&required)!=required) return {};
    return f;
}
inline bool newer32(uint32_t now,uint32_t prev) {
    const auto d=uint32_t(now-prev);
    return d!=0 && d<0x80000000u;
}
// Modular position delta only. Apply the measured sign and wheel diameter outside.
inline int delta15(uint16_t now,uint16_t prev) {
    return ((int(now)-int(prev)+49152)%32768)-16384;
}
} // namespace q5
