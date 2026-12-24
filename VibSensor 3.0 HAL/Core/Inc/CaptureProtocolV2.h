#ifndef BRASENS_CAPTURE_PROTOCOL_V2_H
#define BRASENS_CAPTURE_PROTOCOL_V2_H
#include <stdint.h>
#include <stddef.h>
#include <string.h>
#include <math.h>

/* Explicit byte layout, independent of ABI padding. No hardware or heap dependency. */
#define CAPTURE_V2_VERSION 2U
#define CAPTURE_V2_PACKET_SAMPLES 38U
#define CAPTURE_V2_MAX_SAMPLES 4096U
#define CAPTURE_V2_MAX_FRAME 250U
#define CAPTURE_V2_V_HEADER 22U
#define CAPTURE_V2_D_SIZE 36U
#define CAPTURE_V2_S_SIZE 16U
#define CAPTURE_V2_P_SIZE 20U
#define CAPTURE_V2_C_SIZE 24U
#define CAPTURE_V2_ACK_SIZE 8U
#define CAPTURE_V2_M_SIZE 92U
#define CAPTURE_V2_K_SIZE 24U
#define CAPTURE_V2_M_CRC_OFFSET 88U
#define CAPTURE_V2_METRICS_REFERENCE_VALID 4U
#define CAPTURE_V2_TEMPERATURE_VALID 1U
#define CAPTURE_V2_BATTERY_VALID 2U
typedef struct { char key[6]; uint32_t session, sequence; } CaptureV2Identity;
typedef struct {
    CaptureV2Identity identity;
    uint16_t sampleRate, samples;
    float sensitivity, temperature, battery;
    uint32_t rawCrc32;
    uint8_t flags;
} CaptureV2Summary;
/* Metrics-only telemetry is an independent durable delivery. It never confirms
 * waveform publication. Units are the acquisition contract; explicit byte
 * offsets preserve the deployed V/D/S/P/C layouts and avoid ABI padding. */
typedef struct {
    CaptureV2Summary summary;
    float rmsAccel[3],rmsVel[3],peakAccel[3];
    uint32_t referenceSession,referenceSequence;
    float anomalyScore;
    uint16_t reasonFlags,detectorVersion;
} CaptureV2Metrics;
_Static_assert(sizeof(float)==4, "Protocol v2 requires IEEE-754 binary32");
_Static_assert(CAPTURE_V2_V_HEADER+CAPTURE_V2_PACKET_SAMPLES*6==CAPTURE_V2_MAX_FRAME, "v2 radio limit");
static inline uint16_t CaptureV2_U16(const uint8_t *p) { return (uint16_t)(p[0]|((uint16_t)p[1]<<8)); }
static inline uint32_t CaptureV2_U32(const uint8_t *p) { return (uint32_t)p[0]|((uint32_t)p[1]<<8)|((uint32_t)p[2]<<16)|((uint32_t)p[3]<<24); }
static inline void CaptureV2_Put16(uint8_t *p,uint16_t n) { p[0]=(uint8_t)n;p[1]=(uint8_t)(n>>8); }
static inline void CaptureV2_Put32(uint8_t *p,uint32_t n) { for(unsigned i=0;i<4;++i) p[i]=(uint8_t)(n>>(8*i)); }
static inline float CaptureV2_Float(const uint8_t *p) { uint32_t bits=CaptureV2_U32(p);float value;memcpy(&value,&bits,4);return value; }
static inline void CaptureV2_PutFloat(uint8_t *p,float value) { uint32_t bits;memcpy(&bits,&value,4);CaptureV2_Put32(p,bits); }
/* Standard CRC32, byte table in Flash: no allocation or RAM table. */
static inline uint32_t CaptureV2_CrcUpdate(uint32_t state,const void *bytes,size_t length) {
    static const uint32_t table[256]={
    0x00000000UL,0x77073096UL,0xEE0E612CUL,0x990951BAUL,0x076DC419UL,0x706AF48FUL,0xE963A535UL,0x9E6495A3UL,
    0x0EDB8832UL,0x79DCB8A4UL,0xE0D5E91EUL,0x97D2D988UL,0x09B64C2BUL,0x7EB17CBDUL,0xE7B82D07UL,0x90BF1D91UL,
    0x1DB71064UL,0x6AB020F2UL,0xF3B97148UL,0x84BE41DEUL,0x1ADAD47DUL,0x6DDDE4EBUL,0xF4D4B551UL,0x83D385C7UL,
    0x136C9856UL,0x646BA8C0UL,0xFD62F97AUL,0x8A65C9ECUL,0x14015C4FUL,0x63066CD9UL,0xFA0F3D63UL,0x8D080DF5UL,
    0x3B6E20C8UL,0x4C69105EUL,0xD56041E4UL,0xA2677172UL,0x3C03E4D1UL,0x4B04D447UL,0xD20D85FDUL,0xA50AB56BUL,
    0x35B5A8FAUL,0x42B2986CUL,0xDBBBC9D6UL,0xACBCF940UL,0x32D86CE3UL,0x45DF5C75UL,0xDCD60DCFUL,0xABD13D59UL,
    0x26D930ACUL,0x51DE003AUL,0xC8D75180UL,0xBFD06116UL,0x21B4F4B5UL,0x56B3C423UL,0xCFBA9599UL,0xB8BDA50FUL,
    0x2802B89EUL,0x5F058808UL,0xC60CD9B2UL,0xB10BE924UL,0x2F6F7C87UL,0x58684C11UL,0xC1611DABUL,0xB6662D3DUL,
    0x76DC4190UL,0x01DB7106UL,0x98D220BCUL,0xEFD5102AUL,0x71B18589UL,0x06B6B51FUL,0x9FBFE4A5UL,0xE8B8D433UL,
    0x7807C9A2UL,0x0F00F934UL,0x9609A88EUL,0xE10E9818UL,0x7F6A0DBBUL,0x086D3D2DUL,0x91646C97UL,0xE6635C01UL,
    0x6B6B51F4UL,0x1C6C6162UL,0x856530D8UL,0xF262004EUL,0x6C0695EDUL,0x1B01A57BUL,0x8208F4C1UL,0xF50FC457UL,
    0x65B0D9C6UL,0x12B7E950UL,0x8BBEB8EAUL,0xFCB9887CUL,0x62DD1DDFUL,0x15DA2D49UL,0x8CD37CF3UL,0xFBD44C65UL,
    0x4DB26158UL,0x3AB551CEUL,0xA3BC0074UL,0xD4BB30E2UL,0x4ADFA541UL,0x3DD895D7UL,0xA4D1C46DUL,0xD3D6F4FBUL,
    0x4369E96AUL,0x346ED9FCUL,0xAD678846UL,0xDA60B8D0UL,0x44042D73UL,0x33031DE5UL,0xAA0A4C5FUL,0xDD0D7CC9UL,
    0x5005713CUL,0x270241AAUL,0xBE0B1010UL,0xC90C2086UL,0x5768B525UL,0x206F85B3UL,0xB966D409UL,0xCE61E49FUL,
    0x5EDEF90EUL,0x29D9C998UL,0xB0D09822UL,0xC7D7A8B4UL,0x59B33D17UL,0x2EB40D81UL,0xB7BD5C3BUL,0xC0BA6CADUL,
    0xEDB88320UL,0x9ABFB3B6UL,0x03B6E20CUL,0x74B1D29AUL,0xEAD54739UL,0x9DD277AFUL,0x04DB2615UL,0x73DC1683UL,
    0xE3630B12UL,0x94643B84UL,0x0D6D6A3EUL,0x7A6A5AA8UL,0xE40ECF0BUL,0x9309FF9DUL,0x0A00AE27UL,0x7D079EB1UL,
    0xF00F9344UL,0x8708A3D2UL,0x1E01F268UL,0x6906C2FEUL,0xF762575DUL,0x806567CBUL,0x196C3671UL,0x6E6B06E7UL,
    0xFED41B76UL,0x89D32BE0UL,0x10DA7A5AUL,0x67DD4ACCUL,0xF9B9DF6FUL,0x8EBEEFF9UL,0x17B7BE43UL,0x60B08ED5UL,
    0xD6D6A3E8UL,0xA1D1937EUL,0x38D8C2C4UL,0x4FDFF252UL,0xD1BB67F1UL,0xA6BC5767UL,0x3FB506DDUL,0x48B2364BUL,
    0xD80D2BDAUL,0xAF0A1B4CUL,0x36034AF6UL,0x41047A60UL,0xDF60EFC3UL,0xA867DF55UL,0x316E8EEFUL,0x4669BE79UL,
    0xCB61B38CUL,0xBC66831AUL,0x256FD2A0UL,0x5268E236UL,0xCC0C7795UL,0xBB0B4703UL,0x220216B9UL,0x5505262FUL,
    0xC5BA3BBEUL,0xB2BD0B28UL,0x2BB45A92UL,0x5CB36A04UL,0xC2D7FFA7UL,0xB5D0CF31UL,0x2CD99E8BUL,0x5BDEAE1DUL,
    0x9B64C2B0UL,0xEC63F226UL,0x756AA39CUL,0x026D930AUL,0x9C0906A9UL,0xEB0E363FUL,0x72076785UL,0x05005713UL,
    0x95BF4A82UL,0xE2B87A14UL,0x7BB12BAEUL,0x0CB61B38UL,0x92D28E9BUL,0xE5D5BE0DUL,0x7CDCEFB7UL,0x0BDBDF21UL,
    0x86D3D2D4UL,0xF1D4E242UL,0x68DDB3F8UL,0x1FDA836EUL,0x81BE16CDUL,0xF6B9265BUL,0x6FB077E1UL,0x18B74777UL,
    0x88085AE6UL,0xFF0F6A70UL,0x66063BCAUL,0x11010B5CUL,0x8F659EFFUL,0xF862AE69UL,0x616BFFD3UL,0x166CCF45UL,
    0xA00AE278UL,0xD70DD2EEUL,0x4E048354UL,0x3903B3C2UL,0xA7672661UL,0xD06016F7UL,0x4969474DUL,0x3E6E77DBUL,
    0xAED16A4AUL,0xD9D65ADCUL,0x40DF0B66UL,0x37D83BF0UL,0xA9BCAE53UL,0xDEBB9EC5UL,0x47B2CF7FUL,0x30B5FFE9UL,
    0xBDBDF21CUL,0xCABAC28AUL,0x53B39330UL,0x24B4A3A6UL,0xBAD03605UL,0xCDD70693UL,0x54DE5729UL,0x23D967BFUL,
    0xB3667A2EUL,0xC4614AB8UL,0x5D681B02UL,0x2A6F2B94UL,0xB40BBE37UL,0xC30C8EA1UL,0x5A05DF1BUL,0x2D02EF8DUL,
    };
    const uint8_t *p=bytes;
    for(size_t i=0;i<length;++i) state=(state>>8)^table[(state^p[i])&0xFFU];
    return state;
}
static inline uint32_t CaptureV2_Crc32(const void *bytes,size_t length) { return CaptureV2_CrcUpdate(0xFFFFFFFFUL,bytes,length)^0xFFFFFFFFUL; }
/* CRC(payload || CRC(payload)) has a fixed residue. An M fingerprint excludes
 * its appended checksum, for custody ACKs, transport and queue deduplication. */
static inline uint32_t CaptureV2_Fingerprint(const void *bytes,uint16_t length) {
    const uint8_t *frame=bytes;
    return CaptureV2_Crc32(bytes,length-(frame && length==CAPTURE_V2_M_SIZE && frame[0]=='M' && frame[1]==2 ? 4U:0U));
}
static inline int CaptureV2_KeyValid(const char *key) {
    if(!key) return 0;
    for(unsigned i=0;i<5;++i) if(!((key[i]>='0'&&key[i]<='9')||(key[i]>='A'&&key[i]<='Z')||(key[i]>='a'&&key[i]<='z')||key[i]=='_'||key[i]=='-')) return 0;
    return 1;
}
static inline int CaptureV2_IdentityValid(const CaptureV2Identity *id) { return id && CaptureV2_KeyValid(id->key) && id->key[5]==0 && id->session && id->sequence; }
static inline void CaptureV2_Header(uint8_t *out,char type,const CaptureV2Identity *id,uint8_t flags) {
    out[0]=(uint8_t)type;out[1]=2;memcpy(out+2,id->key,5);out[7]=flags;
    CaptureV2_Put32(out+8,id->session);CaptureV2_Put32(out+12,id->sequence);
}
static inline int CaptureV2_ReadIdentity(const uint8_t *frame,size_t length,CaptureV2Identity *id) {
    if(!frame || !id || length<16 || frame[1]!=2 || !CaptureV2_KeyValid((const char *)frame+2)) return 0;
    memcpy(id->key,frame+2,5);id->key[5]=0;id->session=CaptureV2_U32(frame+8);id->sequence=CaptureV2_U32(frame+12);return 1;
}
static inline uint16_t CaptureV2_Length(const uint8_t *frame,size_t available) {
    if(!frame || available<16 || frame[1]!=2) return 0;
    switch(frame[0]) {
        case 'V': {
            if(available<22) return 0;
            uint16_t n=CaptureV2_U16(frame+16),start=CaptureV2_U16(frame+18),end=CaptureV2_U16(frame+20);
            if(n<2 || n>4096 || start>=n || start%38 || end<=start || end!=((uint32_t)start+38<n ? start+38 : n)) return 0;
            return (uint16_t)(22+(end-start)*6);
        }
        case 'D': return 36;
        case 'S': return 16;
        case 'P': return 20;
        case 'C': return 24;
        case 'M': return CAPTURE_V2_M_SIZE;
        case 'K': return CAPTURE_V2_K_SIZE;
        default: return 0;
    }
}
static inline int CaptureV2_Valid(const uint8_t *frame,uint16_t length) {
    CaptureV2Identity id;
    if(!CaptureV2_ReadIdentity(frame,length,&id) || length!=CaptureV2_Length(frame,length)) return 0;
    if(frame[0]=='S') return frame[7]==0 && id.sequence==0;
    if(frame[0]=='P') return frame[7]==0 && id.sequence!=UINT32_MAX && id.session==id.sequence+1 && CaptureV2_U32(frame+16)==CaptureV2_Crc32(frame,16);
    if(!CaptureV2_IdentityValid(&id)) return 0;
    if(frame[0]=='V') return frame[7]==0;
    if(frame[0]=='C') return frame[7]==0 && CaptureV2_U32(frame+20)==CaptureV2_Crc32(frame,20);
    if(frame[0]=='K') return frame[7]==0 && CaptureV2_U32(frame+20)==CaptureV2_Crc32(frame,20);
    if(frame[0]=='M') {
        if((frame[7]&~7U) || !CaptureV2_U16(frame+16) || CaptureV2_U16(frame+18)<2 ||
           CaptureV2_U16(frame+18)>4096 || !CaptureV2_U16(frame+86) ||
           CaptureV2_U32(frame+88)!=CaptureV2_Crc32(frame,88))return 0;
        float gain=CaptureV2_Float(frame+20),temperature=CaptureV2_Float(frame+24),battery=CaptureV2_Float(frame+28);
        if(!isfinite(gain)||gain<=0||!isfinite(temperature)||!isfinite(battery)||
           (!(frame[7]&1U)&&temperature!=0)||((frame[7]&2U)?battery<0||battery>100:battery!=0))return 0;
        for(unsigned i=0;i<9;++i) {float value=CaptureV2_Float(frame+36+i*4U);if(!isfinite(value)||value<0)return 0;}
        float score=CaptureV2_Float(frame+80);
        if(!isfinite(score)||score<0)return 0;
        if(frame[7]&CAPTURE_V2_METRICS_REFERENCE_VALID)
            return CaptureV2_U32(frame+72)!=0 && CaptureV2_U32(frame+76)!=0;
        return !CaptureV2_U32(frame+72) && !CaptureV2_U32(frame+76) && score==0;
    }
    if(frame[0]!='D' || frame[7]&~3U || !CaptureV2_U16(frame+16) || CaptureV2_U16(frame+18)<2 || CaptureV2_U16(frame+18)>4096) return 0;
    float gain=CaptureV2_Float(frame+20),temperature=CaptureV2_Float(frame+24),battery=CaptureV2_Float(frame+28);
    return isfinite(gain) && gain>0 && isfinite(temperature) && isfinite(battery) &&
        ((frame[7]&1U) || temperature==0) && ((frame[7]&2U) ? battery>=0 && battery<=100 : battery==0);
}
static inline uint16_t CaptureV2_MakeV(uint8_t *out,size_t capacity,const CaptureV2Identity *id,uint16_t samples,uint16_t start,const int16_t *xyz) {
    if(!out || !xyz || !CaptureV2_IdentityValid(id) || samples<2 || samples>4096 || start>=samples || start%38) return 0;
    uint16_t end=(uint32_t)start+38<samples ? start+38 : samples,length=(uint16_t)(22+(end-start)*6);
    if(capacity<length) return 0;
    CaptureV2_Header(out,'V',id,0);CaptureV2_Put16(out+16,samples);CaptureV2_Put16(out+18,start);CaptureV2_Put16(out+20,end);
    for(unsigned i=0;i<(unsigned)(end-start)*3;++i) CaptureV2_Put16(out+22+i*2,(uint16_t)xyz[i]);
    return length;
}
static inline int CaptureV2_MakeD(uint8_t *out,size_t capacity,const CaptureV2Summary *summary) {
    if(!out || !summary || capacity<36 || !CaptureV2_IdentityValid(&summary->identity)) return 0;
    CaptureV2_Header(out,'D',&summary->identity,summary->flags);CaptureV2_Put16(out+16,summary->sampleRate);CaptureV2_Put16(out+18,summary->samples);
    CaptureV2_PutFloat(out+20,summary->sensitivity);CaptureV2_PutFloat(out+24,summary->flags&1U ? summary->temperature : 0);
    CaptureV2_PutFloat(out+28,summary->flags&2U ? summary->battery : 0);CaptureV2_Put32(out+32,summary->rawCrc32);
    return CaptureV2_Valid(out,36);
}
static inline int CaptureV2_ReadD(const uint8_t *frame,uint16_t length,CaptureV2Summary *summary) {
    if(!summary || !CaptureV2_Valid(frame,length) || frame[0]!='D') return 0;
    CaptureV2_ReadIdentity(frame,length,&summary->identity);summary->flags=frame[7];summary->sampleRate=CaptureV2_U16(frame+16);summary->samples=CaptureV2_U16(frame+18);
    summary->sensitivity=CaptureV2_Float(frame+20);summary->temperature=CaptureV2_Float(frame+24);summary->battery=CaptureV2_Float(frame+28);summary->rawCrc32=CaptureV2_U32(frame+32);return 1;
}
static inline uint16_t CaptureV2_MakeM(uint8_t *out,size_t capacity,const CaptureV2Metrics *metrics) {
    if(!out||!metrics||capacity<CAPTURE_V2_M_SIZE||!CaptureV2_IdentityValid(&metrics->summary.identity))return 0;
    const CaptureV2Summary *s=&metrics->summary;
    CaptureV2_Header(out,'M',&s->identity,s->flags);CaptureV2_Put16(out+16,s->sampleRate);CaptureV2_Put16(out+18,s->samples);
    CaptureV2_PutFloat(out+20,s->sensitivity);CaptureV2_PutFloat(out+24,s->flags&1U?s->temperature:0);
    CaptureV2_PutFloat(out+28,s->flags&2U?s->battery:0);CaptureV2_Put32(out+32,s->rawCrc32);
    for(unsigned i=0;i<3;++i) {
        CaptureV2_PutFloat(out+36+i*4U,metrics->rmsAccel[i]);CaptureV2_PutFloat(out+48+i*4U,metrics->rmsVel[i]);
        CaptureV2_PutFloat(out+60+i*4U,metrics->peakAccel[i]);
    }
    CaptureV2_Put32(out+72,metrics->referenceSession);CaptureV2_Put32(out+76,metrics->referenceSequence);
    CaptureV2_PutFloat(out+80,metrics->anomalyScore);CaptureV2_Put16(out+84,metrics->reasonFlags);
    CaptureV2_Put16(out+86,metrics->detectorVersion);CaptureV2_Put32(out+88,CaptureV2_Crc32(out,88));
    return CaptureV2_Valid(out,CAPTURE_V2_M_SIZE)?CAPTURE_V2_M_SIZE:0;
}
static inline int CaptureV2_ReadM(const uint8_t *frame,uint16_t length,CaptureV2Metrics *metrics) {
    if(!metrics||!CaptureV2_Valid(frame,length)||frame[0]!='M')return 0;
    CaptureV2Summary *s=&metrics->summary;CaptureV2_ReadIdentity(frame,length,&s->identity);
    s->flags=frame[7];s->sampleRate=CaptureV2_U16(frame+16);s->samples=CaptureV2_U16(frame+18);
    s->sensitivity=CaptureV2_Float(frame+20);s->temperature=CaptureV2_Float(frame+24);s->battery=CaptureV2_Float(frame+28);s->rawCrc32=CaptureV2_U32(frame+32);
    for(unsigned i=0;i<3;++i) {metrics->rmsAccel[i]=CaptureV2_Float(frame+36+i*4U);metrics->rmsVel[i]=CaptureV2_Float(frame+48+i*4U);metrics->peakAccel[i]=CaptureV2_Float(frame+60+i*4U);}
    metrics->referenceSession=CaptureV2_U32(frame+72);metrics->referenceSequence=CaptureV2_U32(frame+76);
    metrics->anomalyScore=CaptureV2_Float(frame+80);metrics->reasonFlags=CaptureV2_U16(frame+84);metrics->detectorVersion=CaptureV2_U16(frame+86);return 1;
}
static inline uint16_t CaptureV2_MakeK(uint8_t *out,size_t capacity,const uint8_t *request,uint16_t length) {
    CaptureV2Identity id;
    if(!out||capacity<CAPTURE_V2_K_SIZE||!CaptureV2_Valid(request,length)||request[0]!='M'||!CaptureV2_ReadIdentity(request,length,&id))return 0;
    CaptureV2_Header(out,'K',&id,0);CaptureV2_Put32(out+16,CaptureV2_U32(request+88));
    CaptureV2_Put32(out+20,CaptureV2_Crc32(out,20));return CAPTURE_V2_K_SIZE;
}
static inline int CaptureV2_MetricsReceiptMatches(const uint8_t *reply,uint16_t received,const uint8_t *pending,uint16_t length) {
    CaptureV2Identity a,b;
    return CaptureV2_Valid(reply,received)&&reply[0]=='K'&&CaptureV2_Valid(pending,length)&&pending[0]=='M'&&
        CaptureV2_ReadIdentity(reply,received,&a)&&CaptureV2_ReadIdentity(pending,length,&b)&&
        !memcmp(a.key,b.key,6)&&a.session==b.session&&a.sequence==b.sequence&&CaptureV2_U32(reply+16)==CaptureV2_U32(pending+88);
}
static inline int CaptureV2_MakeS(uint8_t *out,size_t capacity,const char *key,uint32_t previousSession) {
    if(!out || capacity<16 || !CaptureV2_KeyValid(key) || key[5]!=0) return 0;
    CaptureV2Identity id;memcpy(id.key,key,6);id.session=previousSession;id.sequence=0;CaptureV2_Header(out,'S',&id,0);return 1;
}
static inline int CaptureV2_MakeP(uint8_t *out,size_t capacity,const char *key,uint32_t previousSession,uint32_t assignedSession) {
    if(!out || capacity<20 || !CaptureV2_KeyValid(key) || key[5]!=0 || previousSession==UINT32_MAX || assignedSession!=previousSession+1) return 0;
    CaptureV2Identity id;memcpy(id.key,key,6);id.session=assignedSession;id.sequence=previousSession;CaptureV2_Header(out,'P',&id,0);
    CaptureV2_Put32(out+16,CaptureV2_Crc32(out,16));return 1;
}
static inline int CaptureV2_MakeC(uint8_t *out,size_t capacity,const CaptureV2Identity *id,uint32_t rawCrc32) {
    if(!out || capacity<24 || !CaptureV2_IdentityValid(id)) return 0;
    CaptureV2_Header(out,'C',id,0);CaptureV2_Put32(out+16,rawCrc32);CaptureV2_Put32(out+20,CaptureV2_Crc32(out,20));return 1;
}
static inline int CaptureV2_CommitMatches(const uint8_t *frame,uint16_t length,const CaptureV2Summary *pending) {
    CaptureV2Identity id;
    return pending && CaptureV2_Valid(frame,length) && frame[0]=='C' && CaptureV2_ReadIdentity(frame,length,&id) &&
        !memcmp(id.key,pending->identity.key,6) && id.session==pending->identity.session && id.sequence==pending->identity.sequence && CaptureV2_U32(frame+16)==pending->rawCrc32;
}
static inline void CaptureV2_MakeAck(uint8_t out[8],const void *packet,uint16_t length,char type) {
    out[0]=(uint8_t)type;out[1]=2;CaptureV2_Put16(out+2,length);CaptureV2_Put32(out+4,CaptureV2_Fingerprint(packet,length));
}
static inline int CaptureV2_AckMatches(const uint8_t *reply,uint16_t received,const void *packet,uint16_t length,char type) {
    if(!reply || received!=8 || (type!='A' && type!='R')) return 0;
    uint8_t expected[8];CaptureV2_MakeAck(expected,packet,length,type);return !memcmp(reply,expected,8);
}
#endif
