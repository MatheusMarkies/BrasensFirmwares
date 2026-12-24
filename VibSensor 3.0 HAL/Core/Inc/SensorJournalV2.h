#ifndef BRASENS_SENSOR_JOURNAL_V2_H
#define BRASENS_SENSOR_JOURNAL_V2_H
#include "FRAM.h"
#include "CaptureProtocolV2.h"
#ifndef SENSOR_V2_SERVICE
#define SENSOR_V2_SERVICE() ((void)0)
#endif

/* A distinct pair of journal slots preserves the deployed v1 journal during
 * staged migration. The waveform area is reused only when no capture is pending. */
#define SENSOR_V2_JOURNAL_MAGIC 0x53325632UL
#define SENSOR_V2_JOURNAL_BASE (FRAM_MEMORY_SIZE-1024UL)
#define SENSOR_V2_CRC_BASE (CAPTURE_V2_MAX_SAMPLES*6UL)
typedef struct {
    uint32_t magic,version,generation,pending,nextPacket,acquisitionSequence,session;
    CaptureV2Summary summary;
    uint8_t reserved[184];
    uint32_t crc;
} SensorJournalV2;
_Static_assert(sizeof(SensorJournalV2)==256,"Sensor v2 journal layout");
_Static_assert(SENSOR_V2_CRC_BASE+108UL*4UL<SENSOR_V2_JOURNAL_BASE,"Sensor v2 storage overlap");
/* Extension within the deployed journal's reserved bytes. M is always sent
 * first; custody cannot advance it. Only a matching server K selects either
 * the full-waveform stage or releases a metrics-only acquisition. */
#define SENSOR_V2_METRICS_OFFSET 4U
static inline int SensorV2_Adaptive(const SensorJournalV2 *state) {
    return state->reserved[0]=='M' && state->reserved[1]=='2';
}
static inline int SensorV2_Analyzing(const SensorJournalV2 *state) {
    return state->pending && state->reserved[0]=='F' && state->reserved[1]=='2';
}
static inline uint64_t SensorV2_AnalysisUnits(const SensorJournalV2 *state) {
    return CaptureV2_U32(state->reserved+8)|((uint64_t)CaptureV2_U32(state->reserved+12)<<32);
}
static inline int SensorV2_MetricsPending(const SensorJournalV2 *state) {
    return state->pending && SensorV2_Adaptive(state) && !state->reserved[3];
}
static inline int SensorV2_FullSelected(const SensorJournalV2 *state) {
    return !SensorV2_Adaptive(state) || state->reserved[2]==1U;
}
static inline uint16_t SensorV2_PacketCount(uint16_t samples) { return (uint16_t)((samples+37U)/38U); }
static inline int SensorV2_Save(I2C_HandleTypeDef *bus,SensorJournalV2 *state) {
    return FRAM_JournalSave(bus,SENSOR_V2_JOURNAL_BASE,state,sizeof(*state))==HAL_OK;
}
static inline int SensorV2_SummaryValid(const CaptureV2Summary *summary) {
    uint8_t frame[CAPTURE_V2_D_SIZE];return CaptureV2_MakeD(frame,sizeof(frame),summary);
}
static inline int SensorV2_Init(I2C_HandleTypeDef *bus,SensorJournalV2 *state) {
    memset(state,0,sizeof(*state));
    int found=FRAM_JournalLoad(bus,SENSOR_V2_JOURNAL_BASE,SENSOR_V2_JOURNAL_MAGIC,state,sizeof(*state));
    if(found<0) return 0;
    if(!found) {
        state->magic=SENSOR_V2_JOURNAL_MAGIC;state->version=1;
        if(!SensorV2_Save(bus,state)) return 0;
    }
    if(SensorV2_Adaptive(state)) {
        CaptureV2Metrics metrics;
        if(state->reserved[2]>1U || state->reserved[3]>1U ||
           (!state->reserved[2] && state->reserved[3]) ||
           !CaptureV2_ReadM(state->reserved+SENSOR_V2_METRICS_OFFSET,CAPTURE_V2_M_SIZE,&metrics) ||
           memcmp(metrics.summary.identity.key,state->summary.identity.key,6) ||
           metrics.summary.identity.session!=state->summary.identity.session ||
           metrics.summary.identity.sequence!=state->summary.identity.sequence ||
           metrics.summary.rawCrc32!=state->summary.rawCrc32) return 0;
    }
    return state->pending<=1 && (!state->pending ||
        (SensorV2_SummaryValid(&state->summary) && state->summary.identity.session==state->session &&
         state->summary.identity.sequence==state->acquisitionSequence &&
         state->nextPacket<=SensorV2_PacketCount(state->summary.samples)));
}
static inline int SensorV2_NeedsSession(const SensorJournalV2 *state) {
    return !state->pending && (!state->session || state->acquisitionSequence==UINT32_MAX);
}
static inline int SensorV2_Provision(I2C_HandleTypeDef *bus,SensorJournalV2 *state,const char *key,const uint8_t *reply,uint16_t length) {
    CaptureV2Identity id;
    if(!SensorV2_NeedsSession(state) || !CaptureV2_Valid(reply,length) || reply[0]!='P' ||
       !CaptureV2_ReadIdentity(reply,length,&id) || memcmp(id.key,key,6) || id.sequence!=state->session) return 0;
    state->session=id.session;state->acquisitionSequence=0;state->nextPacket=0;
    return SensorV2_Save(bus,state);
}
/* Seal the stored waveform with independent per-packet and complete CRCs before
 * committing its identity. No ACK changes this complete-data fingerprint. */
static inline int SensorV2_SealRaw(I2C_HandleTypeDef *bus,const CaptureV2Summary *summary) {
    int16_t xyz[38U*3U];uint32_t whole=0xFFFFFFFFUL;
    for(uint16_t i=0;i<SensorV2_PacketCount(summary->samples);++i) {
        SENSOR_V2_SERVICE();
        uint16_t start=i*38U,count=summary->samples-start;if(count>38U) count=38U;
        uint32_t bytes=count*6U,crc;
        if(FRAM_ReadData(bus,start*6U,(uint8_t*)xyz,bytes)!=HAL_OK) return 0;
        whole=CaptureV2_CrcUpdate(whole,xyz,bytes);crc=CaptureV2_Crc32(xyz,bytes);
        if(FRAM_WriteVerified(bus,SENSOR_V2_CRC_BASE+i*4U,&crc,4)!=HAL_OK) return 0;
    }
    return (whole^0xFFFFFFFFUL)==summary->rawCrc32;
}
static inline int SensorV2_Begin(I2C_HandleTypeDef *bus,SensorJournalV2 *state,const CaptureV2Summary *summary) {
    if(state->pending || SensorV2_NeedsSession(state) || !SensorV2_SummaryValid(summary) ||
       summary->identity.session!=state->session || summary->identity.sequence!=state->acquisitionSequence+1U ||
       !SensorV2_SealRaw(bus,summary)) return 0;
    memset(state->reserved,0,sizeof(state->reserved));
    state->summary=*summary;state->acquisitionSequence=summary->identity.sequence;
    state->pending=1;state->nextPacket=0;return SensorV2_Save(bus,state);
}
static inline int SensorV2_BeginAdaptive(I2C_HandleTypeDef *bus,SensorJournalV2 *state,
                                       const CaptureV2Summary *summary,const CaptureV2Metrics *metrics,int full) {
    uint8_t frame[CAPTURE_V2_M_SIZE];
    if(state->pending || SensorV2_NeedsSession(state) || !SensorV2_SummaryValid(summary) ||
       summary->identity.session!=state->session || summary->identity.sequence!=state->acquisitionSequence+1U ||
       !CaptureV2_MakeM(frame,sizeof(frame),metrics) ||
       memcmp(metrics->summary.identity.key,summary->identity.key,6) ||
       metrics->summary.identity.session!=summary->identity.session ||
       metrics->summary.identity.sequence!=summary->identity.sequence ||
       metrics->summary.rawCrc32!=summary->rawCrc32 || !SensorV2_SealRaw(bus,summary)) return 0;
    state->summary=*summary;state->acquisitionSequence=summary->identity.sequence;
    memset(state->reserved,0,sizeof(state->reserved));
    state->reserved[0]='M';state->reserved[1]='2';state->reserved[2]=full?1U:0U;
    memcpy(state->reserved+SENSOR_V2_METRICS_OFFSET,frame,sizeof(frame));
    state->pending=1;state->nextPacket=0;return SensorV2_Save(bus,state);
}
/* Seal raw acquisition before the longer FFT calculation. A reset resumes the
 * analysis of these same bytes instead of taking/overwriting a new waveform. */
static inline int SensorV2_BeginAnalysis(I2C_HandleTypeDef *bus,SensorJournalV2 *state,
                                       const CaptureV2Summary *summary,uint64_t captureUnits) {
    if(state->pending || SensorV2_NeedsSession(state) || !SensorV2_SummaryValid(summary) ||
       summary->identity.session!=state->session || summary->identity.sequence!=state->acquisitionSequence+1U ||
       !SensorV2_SealRaw(bus,summary))return 0;
    state->summary=*summary;state->acquisitionSequence=summary->identity.sequence;
    memset(state->reserved,0,sizeof(state->reserved));state->reserved[0]='F';state->reserved[1]='2';
    CaptureV2_Put32(state->reserved+8,(uint32_t)captureUnits);
    CaptureV2_Put32(state->reserved+12,(uint32_t)(captureUnits>>32));
    state->pending=1;state->nextPacket=0;return SensorV2_Save(bus,state);
}
static inline int SensorV2_FinishAnalysis(I2C_HandleTypeDef *bus,SensorJournalV2 *state,
                                        const CaptureV2Metrics *metrics,int full) {
    uint8_t frame[CAPTURE_V2_M_SIZE];
    if(!SensorV2_Analyzing(state) || !CaptureV2_MakeM(frame,sizeof(frame),metrics) ||
       memcmp(metrics->summary.identity.key,state->summary.identity.key,6) ||
       metrics->summary.identity.session!=state->summary.identity.session ||
       metrics->summary.identity.sequence!=state->summary.identity.sequence ||
       metrics->summary.rawCrc32!=state->summary.rawCrc32)return 0;
    memset(state->reserved,0,sizeof(state->reserved));
    state->reserved[0]='M';state->reserved[1]='2';state->reserved[2]=full?1U:0U;
    memcpy(state->reserved+SENSOR_V2_METRICS_OFFSET,frame,sizeof(frame));
    return SensorV2_Save(bus,state);
}
static inline int SensorV2_CommitMetrics(I2C_HandleTypeDef *bus,SensorJournalV2 *state,
                                       const uint8_t *reply,uint16_t length) {
    if(!SensorV2_MetricsPending(state) ||
       !CaptureV2_MetricsReceiptMatches(reply,length,state->reserved+SENSOR_V2_METRICS_OFFSET,CAPTURE_V2_M_SIZE)) return 0;
    if(state->reserved[2]) state->reserved[3]=1;
    else state->pending=0;
    state->nextPacket=0;return SensorV2_Save(bus,state);
}
static inline uint16_t SensorV2_ReadPacket(I2C_HandleTypeDef *bus,const SensorJournalV2 *state,uint8_t *out,size_t capacity) {
    if(!state->pending || !SensorV2_SummaryValid(&state->summary)) return 0;
    if(SensorV2_Analyzing(state))return 0;
    if(SensorV2_MetricsPending(state)) {
        if(capacity<CAPTURE_V2_M_SIZE)return 0;
        memcpy(out,state->reserved+SENSOR_V2_METRICS_OFFSET,CAPTURE_V2_M_SIZE);return CAPTURE_V2_M_SIZE;
    }
    uint16_t packets=SensorV2_PacketCount(state->summary.samples);
    if(state->nextPacket==packets) return CaptureV2_MakeD(out,capacity,&state->summary) ? CAPTURE_V2_D_SIZE : 0;
    if(state->nextPacket>packets) return 0;
    int16_t xyz[38U*3U];uint16_t start=(uint16_t)(state->nextPacket*38U),count=state->summary.samples-start;
    if(count>38U) count=38U;
    uint32_t expected;
    if(FRAM_ReadData(bus,start*6U,(uint8_t*)xyz,count*6U)!=HAL_OK ||
       FRAM_ReadData(bus,SENSOR_V2_CRC_BASE+state->nextPacket*4U,(uint8_t*)&expected,4)!=HAL_OK ||
       expected!=CaptureV2_Crc32(xyz,count*6U)) return 0;
    return CaptureV2_MakeV(out,capacity,&state->summary.identity,state->summary.samples,start,xyz);
}
static inline int SensorV2_AcknowledgePacket(I2C_HandleTypeDef *bus,SensorJournalV2 *state) {
    if(!state->pending || SensorV2_Analyzing(state) || SensorV2_MetricsPending(state) || state->nextPacket>SensorV2_PacketCount(state->summary.samples)) return 0;
    if(state->nextPacket==SensorV2_PacketCount(state->summary.samples)) return 1; /* D custody is not remote commit. */
    ++state->nextPacket;return SensorV2_Save(bus,state);
}
static inline int SensorV2_Replay(I2C_HandleTypeDef *bus,SensorJournalV2 *state) {
    if(!state->pending) return 0;
    state->nextPacket=0;return SensorV2_Save(bus,state);
}
static inline int SensorV2_CommitRemote(I2C_HandleTypeDef *bus,SensorJournalV2 *state,const uint8_t *reply,uint16_t length) {
    if(!state->pending || SensorV2_Analyzing(state) || SensorV2_MetricsPending(state) || !CaptureV2_CommitMatches(reply,length,&state->summary)) return 0;
    state->pending=0;state->nextPacket=0;return SensorV2_Save(bus,state);
}
#endif
