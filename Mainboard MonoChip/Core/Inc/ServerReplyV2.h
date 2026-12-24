#ifndef BRASENS_SERVER_REPLY_V2_H
#define BRASENS_SERVER_REPLY_V2_H
#include "CaptureProtocolV2.h"

/* Strict bounded reader for the server's flat v2 receipt object. No heap, floating
 * point conversion, escaped strings or duplicate fields. Future formats fail closed. */
typedef struct { const char *p;size_t n; } ServerReplyV2Span;
static inline int ServerReplyV2_Equal(ServerReplyV2Span a,const char *b) { return a.n==strlen(b)&&!memcmp(a.p,b,a.n); }
static inline void ServerReplyV2_Space(const char **p,const char *end) { while(*p<end&&(**p==' '||**p=='\r'||**p=='\n'||**p=='\t')) ++*p; }
static inline int ServerReplyV2_String(const char **p,const char *end,ServerReplyV2Span *out) {
    if(*p>=end||*(*p)++!='"') return 0;
    out->p=*p;
    while(*p<end&&**p!='"') { if((unsigned char)**p<32||**p=='\\') return 0;++*p; }
    if(*p==end) return 0;
    out->n=(size_t)(*p-out->p);++*p;return 1;
}
static inline int ServerReplyV2_Uint(ServerReplyV2Span a,uint32_t *value) {
    if(!a.n||a.n>10||(a.n>1&&a.p[0]=='0')) return 0;
    uint32_t result=0;
    for(size_t i=0;i<a.n;++i) { unsigned digit=(unsigned)(a.p[i]-'0');if(digit>9||result>(UINT32_MAX-digit)/10) return 0;result=result*10+digit; }
    *value=result;return 1;
}
static inline int ServerReplyV2_Hex(ServerReplyV2Span a,uint32_t *value) {
    if(a.n!=8) return 0;
    uint32_t result=0;
    for(unsigned i=0;i<8;++i) { unsigned digit=(unsigned)(a.p[i]-'0');if(digit>9) { digit=(unsigned)((a.p[i]|32)-'a')+10;if(digit<10||digit>15) return 0; }result=(result<<4)|digit; }
    *value=result;return 1;
}
static inline int ServerReplyV2_Uuid(ServerReplyV2Span a) {
    if(a.n!=36) return 0;
    for(unsigned i=0;i<36;++i) { char c=a.p[i];if(i==8||i==13||i==18||i==23) { if(c!='-') return 0; }
        else if(!((c>='0'&&c<='9')||(c>='a'&&c<='f')||(c>='A'&&c<='F'))) return 0; }
    return 1;
}
static inline int ServerReplyV2_Instant(ServerReplyV2Span a) {
    if(a.n<20||a.n==21||a.n>30||a.p[a.n-1]!='Z') return 0;
    for(size_t i=0;i<a.n-1;++i) { char expected=i==4||i==7?'-':i==10?'T':i==13||i==16?':':i==19?'.':0;
        if(expected ? a.p[i]!=expected : (a.p[i]<'0'||a.p[i]>'9')) return 0; }
    return 1;
}
/* Return native P/C/K only for a complete receipt bound to this in-flight frame. */
static inline uint16_t ServerReplyV2_Make(const uint8_t *request,uint16_t length,const char *body,size_t size,uint8_t *reply,size_t capacity) {
    static const char *names[]={"protocolVersion","status","captureSession","captureSequence","rawCrc32","captureId","timestamp","expiresAt","captureIntervalSeconds","packetSamples","metricsCrc32","metricsId"};
    if(!body||!size||size>400||!reply||!CaptureV2_Valid(request,length)||(request[0]!='S'&&request[0]!='D'&&request[0]!='M')) return 0;
    const char *p=body,*end=body+size;ServerReplyV2Span fields[12]={{0}},name,value;unsigned seen=0,quoted=0;
    ServerReplyV2_Space(&p,end);if(p==end||*p++!='{') return 0;
    for(;;) {
        ServerReplyV2_Space(&p,end);if(!ServerReplyV2_String(&p,end,&name)) return 0;
        unsigned i;for(i=0;i<12;++i) if(ServerReplyV2_Equal(name,names[i])) break;
        if(i==12||(seen&(1U<<i))) return 0;
        ServerReplyV2_Space(&p,end);if(p==end||*p++!=':') return 0;ServerReplyV2_Space(&p,end);
        if(p<end&&*p=='"') { if(!ServerReplyV2_String(&p,end,&value)) return 0;quoted|=1U<<i; }
        else { value.p=p;while(p<end&&*p>='0'&&*p<='9') ++p;value.n=(size_t)(p-value.p);if(!value.n) return 0; }
        fields[i]=value;seen|=1U<<i;ServerReplyV2_Space(&p,end);if(p==end) return 0;
        if(*p=='}') { ++p;break; }if(*p++!=',') return 0;
    }
    ServerReplyV2_Space(&p,end);if(p!=end) return 0;
    uint32_t version,session;CaptureV2Identity id;CaptureV2_ReadIdentity(request,length,&id);
    if(!ServerReplyV2_Uint(fields[0],&version)||version!=2||!ServerReplyV2_Hex(fields[2],&session)) return 0;
    if(request[0]=='S') {
        uint32_t cadence,packet;
        if(seen!=0x307U||quoted!=6U||!ServerReplyV2_Equal(fields[1],"provisioned")||id.session==UINT32_MAX||session!=id.session+1||
           !ServerReplyV2_Uint(fields[8],&cadence)||cadence!=900||!ServerReplyV2_Uint(fields[9],&packet)||packet!=38) return 0;
        return CaptureV2_MakeP(reply,capacity,id.key,id.session,session)?20:0;
    }
    uint32_t sequence,crc;
    if(request[0]=='M') {
        if(seen!=0xCCFU||quoted!=0x8C6U||!ServerReplyV2_Equal(fields[1],"metrics-committed")||session!=id.session||
           !ServerReplyV2_Uint(fields[3],&sequence)||sequence!=id.sequence||
           !ServerReplyV2_Uint(fields[10],&crc)||crc!=CaptureV2_U32(request+88)||
           !ServerReplyV2_Uuid(fields[11])||!ServerReplyV2_Instant(fields[6])||!ServerReplyV2_Instant(fields[7]))return 0;
        return CaptureV2_MakeK(reply,capacity,request,length);
    }
    if(seen!=0xFFU||quoted!=0xE6U||!ServerReplyV2_Equal(fields[1],"committed")||session!=id.session||
       !ServerReplyV2_Uint(fields[3],&sequence)||sequence!=id.sequence||!ServerReplyV2_Uint(fields[4],&crc)||crc!=CaptureV2_U32(request+32)||
       !ServerReplyV2_Uuid(fields[5])||!ServerReplyV2_Instant(fields[6])||!ServerReplyV2_Instant(fields[7])) return 0;
    return CaptureV2_MakeC(reply,capacity,&id,crc)?24:0;
}
/* Complete A76xx HTTPREAD envelope, including its byte count and terminal marker.
 * An initial OK is not completion: native A76xx emits it before the body. */
static inline int ServerReplyV2_HttpBody(const char *buffer,size_t available,const char **body,size_t *length) {
    if(!buffer||!body||!length||available>499) return 0;
    const char *header=NULL,*end=buffer+available;
    for(size_t i=0;i+11<=available;++i) if(!memcmp(buffer+i,"+HTTPREAD: ",11)) { header=buffer+i+11;break; }
    if(!header) return 0;
    const char *p=header;while(p<end&&*p>='0'&&*p<='9') ++p;
    ServerReplyV2Span digits={header,(size_t)(p-header)};uint32_t bytes;
    if(!ServerReplyV2_Uint(digits,&bytes)||!bytes||bytes>400||end-p<2||memcmp(p,"\r\n",2)) return 0;
    p+=2;if((size_t)(end-p)<bytes+2||memcmp(p+bytes,"\r\n",2)) return 0;
    const char *tail=p+bytes+2;size_t rest=(size_t)(end-tail);
    if((rest>=14&&!memcmp(tail,"+HTTPREAD: 0\r\n",14))||(rest>=4&&!memcmp(tail,"OK\r\n",4))) { *body=p;*length=bytes;return 1; }
    return 0;
}
#endif
