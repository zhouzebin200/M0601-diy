#include "q5.hpp"
#include <fstream>
#include <iostream>
#include <limits>
#include <vector>
using Bytes=std::vector<uint8_t>;
static Bytes fixture(const std::string& name) {
    std::ifstream in("vectors/"+name+".hex");
    if (!in) throw std::runtime_error("run from examples/m0601_q5 (vectors missing)");
    Bytes data;
    unsigned x;
    while(in>>std::hex>>x) data.push_back(uint8_t(x));
    return data;
}
#define CHECK(x) do {if(!(x)) throw std::runtime_error(#x);} while(false)
static void compare(const q5::Frame& cmd,const std::string& name) {
    CHECK(Bytes(cmd.begin(),cmd.end())==fixture(name));
}
int main() try {
    // Test values only. Never use these steering positions for a real chassis.
    const auto a=q5::steer14(3,32768,100,500), b=q5::steer14(2,32768,100,500);
    compare(q5::pair(0x1234,123456,a,b,0.25,-0.5),"command");
    compare(q5::stop(0x1235,128456),"stop");
    compare(q5::emergency(0x1236,133456),"emergency");
    for (int i=-5120;i<=5120;i++) {
        auto s=q5::speed(3,i/32.0);
        CHECK(s[2]==0 && s[3]==0 && ((s[4]<<8)|s[5])==uint16_t(i));
        CHECK(((s[6]<<8)|s[7])==(i?0x5135:0));
    }
    CHECK(q5::quantize(.5/32)==0 && q5::quantize(-1.5/32)==-2);
    for (double x:{160.01,-161.,std::numeric_limits<double>::quiet_NaN()}) {
        bool rejected=false;
        try {q5::speed(3,x);} catch(const std::invalid_argument&) {rejected=true;}
        CHECK(rejected);
    }
    for (std::string name:{"f407","h750"}) {
        auto data=fixture(name);
        auto f=q5::parse(data.data(),data.size());
        CHECK(f && f->pair_valid() && f->uptime_ms==10000 && f->status==4);
        CHECK(f->wheel[3].position==1234 && f->wheel[2].position==32765);
        CHECK(f->wheel[3].measured==.21875 && f->wheel[2].measured==-.46875);
        CHECK(f->wheel[3].target==.25 && f->wheel[2].target==-.5);
        if(name=="h750") CHECK(f->wheel[8].valid() && f->wheel[8].measured==1.03125);
        for(int id:{3,2}) std::cout<<name<<" ID "<<id<<" target "<<f->wheel[id].target
            <<" measured "<<f->wheel[id].measured<<" rpm\n";
        for(size_t k=0;k<data.size();k++) CHECK(!q5::parse(data.data(),k));
        data.back()^=1;
        CHECK(!q5::parse(data.data(),data.size()));
        q5::put16(&data[18],65535);
        q5::put16(&data[data.size()-2],q5::crc16(data.data(),data.size()-2));
        CHECK(!q5::parse(data.data(),data.size()));
    }
    for (auto name:{"integer","missing","fault","stale","duplicate"}) {
        auto data=fixture(name);
        auto f=q5::parse(data.data(),data.size());
        CHECK(!f || !f->pair_valid());
    }
    CHECK(q5::newer32(1,0xffffffffu) && !q5::newer32(4,4));
    CHECK(q5::delta15(3,32765)==6 && q5::delta15(32765,3)==-6);
    std::cout<<"PASS 10241 Q5 codes, UDP fixtures, stop and invalid frames\n";
    return 0;
} catch (const std::exception& e) {std::cerr<<e.what()<<'\n';return 1;}
