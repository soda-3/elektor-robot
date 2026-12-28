#pragma once
#include <cstdint>
#include <cstring>
namespace robot_ota {
struct Header {
    uint8_t magic[12];
    char version[16];
    uint32_t size;
    uint8_t hash[32];
    uint8_t length;
    uint8_t signature[79];
};
static_assert(sizeof(Header)==144);
inline int64_t number(const char* p) {
    int64_t result=0;
    for(int i=0;i<3;i++) {
        unsigned n=0;
        const char* start=p;
        while (*p>='0' && *p<='9') {
            n=n*10+(*p++-'0');
            if(p-start>4) return -1;
        }
        if(start==p || (p-start>1 && *start=='0') || *p!=(i==2?'\0':'.')) return -1;
        ++p;
        result=result*10000+n;
    }
    return result;
}
inline bool sane(const Header& h) {
    return !std::memcmp(h.magic,"ELK-S3-OTA1\0",12) && !h.version[15] &&
        number(h.version)>=0 && h.size>=256 && h.size<=0x300000 &&
        h.length>=8 && h.length<=72;
}
}
