// POSIX UDP example. Both endpoints are bound to 127.0.0.1, ephemeral ports.
// Reuse send_frame() and receive() in the existing, already supervised control loop.
#include "q5.hpp"
#include <arpa/inet.h>
#include <sys/socket.h>
#include <unistd.h>
#include <fstream>
#include <iostream>
#include <vector>
struct Endpoint {
    int fd=::socket(AF_INET,SOCK_DGRAM,0);
    sockaddr_in addr{};
    Endpoint(){
        addr.sin_family=AF_INET;
        addr.sin_addr.s_addr=htonl(INADDR_LOOPBACK);
        socklen_t len=sizeof(addr);
        timeval t{1,0};
        if(fd<0 || bind(fd,reinterpret_cast<sockaddr*>(&addr),len)<0 ||
           getsockname(fd,reinterpret_cast<sockaddr*>(&addr),&len)<0 ||
           setsockopt(fd,SOL_SOCKET,SO_RCVTIMEO,&t,sizeof(t))<0)
            throw std::runtime_error("UDP initialization failed");
    }
    Endpoint(const Endpoint&)=delete;
    ~Endpoint(){ close(fd); }
};
template<class Buffer>
void send_frame(int fd,const sockaddr_in& dest,const Buffer& data){
    const auto sent=sendto(fd,data.data(),data.size(),0,
        reinterpret_cast<const sockaddr*>(&dest),sizeof(dest));
    if(sent!=static_cast<ssize_t>(data.size())) throw std::runtime_error("sendto failed");
}
q5::Feedback receive(int fd,const sockaddr_in& expected){
    std::array<uint8_t,2049> data{};
    sockaddr_in peer{};
    socklen_t size=sizeof(peer);
    const auto n=recvfrom(fd,data.data(),data.size(),0,reinterpret_cast<sockaddr*>(&peer),&size);
    if(n<=0 || expected.sin_addr.s_addr!=peer.sin_addr.s_addr || expected.sin_port!=peer.sin_port)
        throw std::runtime_error("timeout or wrong source");
    const auto result=q5::parse(data.data(),size_t(n));
    if(!result || !result->pair_valid()) throw std::runtime_error("invalid wheel telemetry");
    return *result;
}
int main() try {
    Endpoint host,command,feedback;
    // Simulation only. Real positions must come from the student's steering planner.
    const auto frame=q5::pair(0x1234,123456,q5::steer14(3,32768,100,500),
                               q5::steer14(2,32768,100,500),.25,-.5);
    send_frame(host.fd,command.addr,frame);
    q5::Frame got{};
    if(recv(command.fd,got.data(),got.size(),0)!=ssize_t(got.size()) || got!=frame)
        throw std::runtime_error("loopback command mismatch");
    std::ifstream file("vectors/h750.hex");
    std::vector<uint8_t> mock;
    unsigned x;
    while(file>>std::hex>>x) mock.push_back(uint8_t(x));
    if(mock.empty()) throw std::runtime_error("missing vectors/h750.hex");
    send_frame(feedback.fd,host.addr,mock);
    const auto f=receive(host.fd,feedback.addr);
    std::cout<<"PASS loopback: seq "<<f.seq<<", ID3 "<<f.wheel[3].measured
             <<", ID2 "<<f.wheel[2].measured<<" rpm\n";
    return 0;
} catch(const std::exception& e){std::cerr<<e.what()<<'\n';return 1;}
