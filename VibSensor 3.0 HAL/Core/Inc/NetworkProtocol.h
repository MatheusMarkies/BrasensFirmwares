#ifndef BRASENS_NETWORK_PROTOCOL_H
#define BRASENS_NETWORK_PROTOCOL_H
#include <stdint.h>
#include <stddef.h>
#include <string.h>
#include "CaptureProtocolV2.h"

/* Addressed transport preserves the deployed capture codecs and waveform.
 * Every frame carries the complete gateway and sensor UIDs. Large logical
 * capture packets are transported in two parts, not silently truncated. */
#define NETWORK_MAGIC 0xB3U
#define NETWORK_VERSION 1U
#define NETWORK_UID_SIZE 12U
#define NETWORK_HEADER_SIZE 40U
#define NETWORK_TRAILER_SIZE 4U
#define NETWORK_MAX_FRAME 252U
#define NETWORK_PART_SIZE 208U
#define NETWORK_MAX_PACKET 252U
#define NETWORK_DISCOVER 'Q'
#define NETWORK_OFFER 'O'
#define NETWORK_JOIN 'J'
#define NETWORK_JOINED 'Y'
#define NETWORK_DATA 'T'
#define NETWORK_PART_ACK 'K'
#define NETWORK_RECEIPT 'A'
#define NETWORK_BUSY 'B'
#define NETWORK_RELEASE 'L'
#define NETWORK_PROBE 'U'
#define NETWORK_STATUS 'F'

static inline uint16_t Network_U16(const uint8_t *p) { return (uint16_t)(p[0]|((uint16_t)p[1]<<8)); }
static inline uint32_t Network_U32(const uint8_t *p) { return (uint32_t)p[0]|((uint32_t)p[1]<<8)|((uint32_t)p[2]<<16)|((uint32_t)p[3]<<24); }
static inline void Network_Put16(uint8_t *p,uint16_t n) { p[0]=(uint8_t)n;p[1]=(uint8_t)(n>>8); }
static inline void Network_Put32(uint8_t *p,uint32_t n) { for(unsigned i=0;i<4;++i)p[i]=(uint8_t)(n>>(i*8)); }
static inline uint32_t Network_Crc32(const void *bytes,size_t n) {
    const uint8_t *p=bytes;uint32_t crc=0xffffffffUL;
    for(size_t i=0;i<n;++i) { crc^=p[i];for(unsigned b=0;b<8;++b)crc=(crc>>1)^((crc&1U)?0xedb88320UL:0); }
    return crc^0xffffffffUL;
}
static inline uint32_t Network_PacketCrc32(const uint8_t *packet,uint16_t length) {
    return CaptureV2_Fingerprint(packet,length);
}
/* Canonical bytes follow the current MB-%08lx%08lx%08lx string exactly. */
static inline void Network_Uid(uint8_t out[12],uint32_t a,uint32_t b,uint32_t c) {
    uint32_t words[3]={a,b,c};
    for(unsigned w=0;w<3;++w)for(unsigned bidx=0;bidx<4;++bidx)out[w*4+bidx]=(uint8_t)(words[w]>>(24-bidx*8));
}
static inline int Network_UidValid(const uint8_t *uid) {
    unsigned nonzero=0;for(unsigned i=0;i<12;++i)nonzero|=uid[i];return nonzero!=0;
}
static inline void Network_HexUid(char out[25],const uint8_t uid[12]) {
    const char alphabet[]="0123456789abcdef";
    for(unsigned i=0;i<12;++i){out[i*2]=alphabet[uid[i]>>4];out[i*2+1]=alphabet[uid[i]&15U];}out[24]=0;
}
static inline void Network_CompactUid(char out[20],const uint8_t uid[12]) {
    const char alphabet[]="ABCDEFGHIJKLMNOPQRSTUVWXYZabcdefghijklmnopqrstuvwxyz0123456789-_";
    memcpy(out,"MB-",3);
    for(unsigned i=0;i<4;++i){uint32_t v=((uint32_t)uid[i*3]<<16)|((uint32_t)uid[i*3+1]<<8)|uid[i*3+2];
        for(unsigned j=0;j<4;++j)out[3+i*4+j]=alphabet[(v>>(18-j*6))&63U];}out[19]=0;
}
static inline uint16_t Network_Make(uint8_t *out,size_t capacity,char kind,const uint8_t gateway[12],
        const uint8_t sensor[12],uint32_t generation,uint8_t part,uint8_t parts,
        uint16_t packetLength,uint32_t packetCrc,const void *payload,uint8_t payloadLength) {
    uint16_t size=(uint16_t)(44U+payloadLength);
    if(!out||!gateway||!sensor||!generation||payloadLength>208U||capacity<size||(!payload&&payloadLength))return 0;
    out[0]=NETWORK_MAGIC;out[1]=NETWORK_VERSION;out[2]=(uint8_t)kind;out[3]=part;out[4]=parts;out[5]=payloadLength;
    memcpy(out+6,gateway,12);memcpy(out+18,sensor,12);Network_Put32(out+30,generation);
    Network_Put16(out+34,packetLength);Network_Put32(out+36,packetCrc);
    if(payloadLength)memcpy(out+40,payload,payloadLength);
    Network_Put32(out+40+payloadLength,Network_Crc32(out,40+payloadLength));return size;
}
static inline uint16_t Network_Control(uint8_t *out,size_t capacity,char kind,const uint8_t gateway[12],
        const uint8_t sensor[12],uint32_t generation,const void *payload,uint8_t payloadLength) {
    return Network_Make(out,capacity,kind,gateway,sensor,generation,0,1,payloadLength,
        Network_Crc32(payload,payloadLength),payload,payloadLength);
}
static inline uint16_t Network_Data(uint8_t *out,size_t capacity,const uint8_t gateway[12],
        const uint8_t sensor[12],uint32_t generation,const uint8_t *packet,uint16_t length,uint8_t part) {
    if(!packet||!length||length>252U)return 0;
    uint8_t parts=(length>208U)?2:1;if(part>=parts)return 0;
    uint16_t offset=part*208U,count=length-offset;if(count>208U)count=208U;
    return Network_Make(out,capacity,NETWORK_DATA,gateway,sensor,generation,part,parts,length,
        Network_PacketCrc32(packet,length),packet+offset,(uint8_t)count);
}
static inline int Network_Valid(const uint8_t *p,uint16_t length) {
    if(!p||length<44||length>252||p[0]!=NETWORK_MAGIC||p[1]!=NETWORK_VERSION||p[5]>208||length!=44U+p[5]
        ||!Network_UidValid(p+18)||!Network_U32(p+30)||Network_U32(p+40+p[5])!=Network_Crc32(p,40+p[5]))return 0;
    int broadcast=p[2]==NETWORK_DISCOVER||p[2]==NETWORK_PROBE;
    if(!broadcast&&!Network_UidValid(p+6))return 0;
    if(broadcast&&Network_UidValid(p+6))return 0;
    if(p[2]==NETWORK_DATA||p[2]==NETWORK_PART_ACK||p[2]==NETWORK_RECEIPT) {
        uint16_t logical=Network_U16(p+34);uint8_t parts=logical>208?2:1;
        if(!logical||logical>252||p[4]!=parts||p[3]>=parts)return 0;
        if(p[2]==NETWORK_DATA){uint16_t n=logical-p[3]*208U;if(n>208)n=208;return p[5]==n;}
        if(p[2]==NETWORK_PART_ACK)return p[3]==0&&p[4]==2&&p[5]==0;
        return p[3]==p[4]-1&&(p[5]==8||p[5]==20||p[5]==24);
    }
    uint8_t expected;
    switch(p[2]) {
        case NETWORK_DISCOVER: expected=0;break;
        case NETWORK_OFFER: expected=8;break;
        case NETWORK_JOIN:
            expected=6;
            if(p[5]!=6 || p[45]!=0) return 0;
            for(unsigned i=40;i<45;++i) if(!((p[i]>='0'&&p[i]<='9')||(p[i]>='A'&&p[i]<='Z')||
                (p[i]>='a'&&p[i]<='z')||p[i]=='_'||p[i]=='-')) return 0;
            break;
        case NETWORK_JOINED: expected=0;break;
        case NETWORK_BUSY: expected=1;break;
        case NETWORK_RELEASE: expected=0;break;
        case NETWORK_PROBE: expected=4;if(p[5]!=4||!Network_U32(p+40))return 0;break;
        case NETWORK_STATUS: expected=12;if(p[5]!=12||!Network_U32(p+40))return 0;break;
        default:return 0;
    }
    return p[3]==0&&p[4]==1&&p[5]==expected&&Network_U16(p+34)==expected
        &&Network_U32(p+36)==Network_Crc32(p+40,expected);
}
static inline int Network_For(const uint8_t *frame,uint16_t length,const uint8_t gateway[12],const uint8_t sensor[12],uint32_t generation) {
    return Network_Valid(frame,length)&&!memcmp(frame+6,gateway,12)&&!memcmp(frame+18,sensor,12)
        &&Network_U32(frame+30)==generation;
}
static inline int Network_SamePacket(const uint8_t *a,const uint8_t *b) {
    return !memcmp(a+6,b+6,34); /* identities, generation, logical length and CRC */
}
static inline uint16_t Network_Assemble(const uint8_t *first,uint16_t firstLength,
        const uint8_t *second,uint16_t secondLength,uint8_t out[252]) {
    if(!out||!Network_Valid(first,firstLength)||first[2]!=NETWORK_DATA||first[3]!=0)return 0;
    uint16_t length=Network_U16(first+34);uint8_t parts=first[4];uint32_t expected=Network_U32(first+36);
    if(parts==2&&(!Network_Valid(second,secondLength)||second[2]!=NETWORK_DATA||second[3]!=1||out==second
        ||!Network_SamePacket(first,second)))return 0;
    /* The uploader may reuse its first-record buffer; preserve header fields
       before the overlap-safe move to avoid a second static waveform buffer. */
    memmove(out,first+40,first[5]);if(parts==2)memcpy(out+208,second+40,second[5]);
    return Network_PacketCrc32(out,length)==expected?length:0;
}
static inline uint16_t Network_Reply(uint8_t *out,size_t capacity,const uint8_t *request,char kind,const void *payload,uint8_t length) {
    return Network_Make(out,capacity,kind,request+6,request+18,Network_U32(request+30),request[3],request[4],
        Network_U16(request+34),Network_U32(request+36),payload,length);
}
#endif
