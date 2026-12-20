#include "project_a.hpp"
#include <array>
#include <iomanip>
#include <sstream>
#include <locale>

namespace project_a {
namespace {
using U=std::uint32_t;
constexpr U rot(U x,unsigned n) noexcept {return (x>>n)|(x<<(32-n));}
// FIPS 180-4 SHA-256 initial state and round constants. No external runtime dependency.
constexpr std::array<U,64> K={
0x428a2f98,0x71374491,0xb5c0fbcf,0xe9b5dba5,0x3956c25b,0x59f111f1,0x923f82a4,0xab1c5ed5,
0xd807aa98,0x12835b01,0x243185be,0x550c7dc3,0x72be5d74,0x80deb1fe,0x9bdc06a7,0xc19bf174,
0xe49b69c1,0xefbe4786,0x0fc19dc6,0x240ca1cc,0x2de92c6f,0x4a7484aa,0x5cb0a9dc,0x76f988da,
0x983e5152,0xa831c66d,0xb00327c8,0xbf597fc7,0xc6e00bf3,0xd5a79147,0x06ca6351,0x14292967,
0x27b70a85,0x2e1b2138,0x4d2c6dfc,0x53380d13,0x650a7354,0x766a0abb,0x81c2c92e,0x92722c85,
0xa2bfe8a1,0xa81a664b,0xc24b8b70,0xc76c51a3,0xd192e819,0xd6990624,0xf40e3585,0x106aa070,
0x19a4c116,0x1e376c08,0x2748774c,0x34b0bcb5,0x391c0cb3,0x4ed8aa4a,0x5b9cca4f,0x682e6ff3,
0x748f82ee,0x78a5636f,0x84c87814,0x8cc70208,0x90befffa,0xa4506ceb,0xbef9a3f7,0xc67178f2};
void block(std::array<U,8>& h,const unsigned char* b) {
    std::array<U,64> w{};
    for(unsigned i=0;i<16;++i) w[i]=(U(b[4*i])<<24)|(U(b[4*i+1])<<16)|(U(b[4*i+2])<<8)|U(b[4*i+3]);
    for(unsigned i=16;i<64;++i) {const U x=w[i-15],y=w[i-2];w[i]=w[i-16]+(rot(x,7)^rot(x,18)^(x>>3))+w[i-7]+(rot(y,17)^rot(y,19)^(y>>10));}
    U a=h[0],b0=h[1],c=h[2],d=h[3],e=h[4],f=h[5],g=h[6],hh=h[7];
    for(unsigned i=0;i<64;++i){const U t1=hh+(rot(e,6)^rot(e,11)^rot(e,25))+((e&f)^((~e)&g))+K[i]+w[i];const U t2=(rot(a,2)^rot(a,13)^rot(a,22))+((a&b0)^(a&c)^(b0&c));hh=g;g=f;f=e;e=d+t1;d=c;c=b0;b0=a;a=t1+t2;}
    h[0]+=a;h[1]+=b0;h[2]+=c;h[3]+=d;h[4]+=e;h[5]+=f;h[6]+=g;h[7]+=hh;
}
}
std::string sha256(const std::string& data) {
    std::array<U,8> h={0x6a09e667,0xbb67ae85,0x3c6ef372,0xa54ff53a,0x510e527f,0x9b05688c,0x1f83d9ab,0x5be0cd19};
    const auto* bytes=reinterpret_cast<const unsigned char*>(data.data()); std::size_t offset=0;
    for(;data.size()-offset>=64;offset+=64) block(h,bytes+offset);
    std::array<unsigned char,128> tail{}; const std::size_t left=data.size()-offset;
    for(std::size_t i=0;i<left;++i) tail[i]=bytes[offset+i];
    tail[left]=0x80; const std::size_t total=left<56?64:128;
    const auto bits=static_cast<std::uint64_t>(data.size())*8;
    for(unsigned i=0;i<8;++i) tail[total-1-i]=static_cast<unsigned char>(bits>>(8*i));
    block(h,tail.data()); if(total==128) block(h,tail.data()+64);
    std::ostringstream s;s.imbue(std::locale::classic());s<<std::hex<<std::setfill('0');for(auto x:h)s<<std::setw(8)<<x;return s.str();
}
}
