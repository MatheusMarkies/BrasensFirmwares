#ifndef BRASENS_SENSOR_ADAPTIVE_H
#define BRASENS_SENSOR_ADAPTIVE_H
#include "FRAM.h"
#include "CaptureProtocolV2.h"
#include "SensorSpectrum.h"

#ifndef SENSOR_ADAPTIVE_SERVICE
#define SENSOR_ADAPTIVE_SERVICE() ((void)0)
#endif
#ifndef SENSOR_FULL_INTERVAL_MS
#define SENSOR_FULL_INTERVAL_MS 3600000UL
#endif
#define SENSOR_ADAPTIVE_MAGIC 0x53414431UL
#define SENSOR_ADAPTIVE_FEATURE_MAGIC 0x53414631UL
#define SENSOR_ADAPTIVE_FFT_BASE 32768UL
#define SENSOR_ADAPTIVE_ENERGY_BASE 40960UL
#define SENSOR_ADAPTIVE_CANDIDATE_BASE 49152UL
#define SENSOR_ADAPTIVE_BANDS_BASE (SENSOR_ADAPTIVE_CANDIDATE_BASE+256UL)
#define SENSOR_ADAPTIVE_REFERENCE0 65536UL
#define SENSOR_ADAPTIVE_REFERENCE1 67584UL
#define SENSOR_ADAPTIVE_STATE_BASE 69632UL

enum {
    SENSOR_ADAPTIVE_FIRST=1U, SENSOR_ADAPTIVE_PERIODIC=2U,
    SENSOR_ADAPTIVE_RMS=4U, SENSOR_ADAPTIVE_SHAPE=8U,
    SENSOR_ADAPTIVE_BAND=16U, SENSOR_ADAPTIVE_CLIPPED=32U,
    SENSOR_ADAPTIVE_REFERENCE_ERROR=64U
};
typedef struct {
    uint32_t magic,version,generation,valid;
    uint64_t nextPeriodicUnits,lastSeenUnits;
    uint32_t bank,referenceSession,referenceSequence,referenceRawCrc,featureCrc,detectorVersion;
    uint8_t reserved[196];
    uint32_t crc;
} SensorAdaptiveState;
typedef struct {
    uint32_t magic,version,generation,session,sequence,rawCrc,bandsCrc,reasons;
    uint64_t captureUnits;
    SensorSpectrumResult result;
    uint8_t reserved[252U-40U-sizeof(SensorSpectrumResult)];
    uint32_t crc;
} SensorAdaptiveFeature;
_Static_assert(sizeof(SensorAdaptiveState)==256,"Adaptive state ABI");
_Static_assert(sizeof(SensorAdaptiveFeature)==256,"Adaptive feature ABI");
_Static_assert(SENSOR_ADAPTIVE_STATE_BASE+512UL<FRAM_MEMORY_SIZE-2048UL,"Adaptive/network overlap");
_Static_assert(SENSOR_ADAPTIVE_BANDS_BASE+SENSOR_SPECTRUM_BANDS_BYTES<SENSOR_ADAPTIVE_REFERENCE0,"Adaptive scratch/reference overlap");

static inline uint32_t SensorAdaptive_Bank(uint32_t bank) {
    return bank?SENSOR_ADAPTIVE_REFERENCE1:SENSOR_ADAPTIVE_REFERENCE0;
}
static inline uint64_t SensorAdaptive_PeriodUnits(uint32_t lsiHz) {
    return ((uint64_t)SENSOR_FULL_INTERVAL_MS*lsiHz)/(128000UL);
}
static inline int SensorAdaptive_BandsCrc(I2C_HandleTypeDef *bus,uint32_t base,uint32_t *crc) {
    uint8_t block[64];uint32_t running=0xFFFFFFFFUL;
    for(uint32_t offset=0;offset<SENSOR_SPECTRUM_BANDS_BYTES;offset+=sizeof(block)) {
        SENSOR_ADAPTIVE_SERVICE();
        if(FRAM_ReadData(bus,base+offset,block,sizeof(block))!=HAL_OK)return 0;
        running=CaptureV2_CrcUpdate(running,block,sizeof(block));
    }
    *crc=running^0xFFFFFFFFUL;return 1;
}
static inline int SensorAdaptive_ReadFeature(I2C_HandleTypeDef *bus,uint32_t base,SensorAdaptiveFeature *feature) {
    uint32_t crc;
    return FRAM_ReadData(bus,base,(uint8_t*)feature,sizeof(*feature))==HAL_OK &&
        feature->magic==SENSOR_ADAPTIVE_FEATURE_MAGIC && feature->version==1 &&
        feature->crc==FRAM_Crc32(feature,sizeof(*feature)-4U) &&
        SensorSpectrum_ValidResult(&feature->result) &&
        SensorAdaptive_BandsCrc(bus,base+256U,&crc) && crc==feature->bandsCrc;
}
static inline int SensorAdaptive_Save(I2C_HandleTypeDef *bus,SensorAdaptiveState *state) {
    return FRAM_JournalSave(bus,SENSOR_ADAPTIVE_STATE_BASE,state,sizeof(*state))==HAL_OK;
}
static inline int SensorAdaptive_Init(I2C_HandleTypeDef *bus,SensorAdaptiveState *state,uint64_t nowUnits) {
    memset(state,0,sizeof(*state));
    int found=FRAM_JournalLoad(bus,SENSOR_ADAPTIVE_STATE_BASE,SENSOR_ADAPTIVE_MAGIC,state,sizeof(*state));
    if(found<0)return 0;
    if(!found) {
        state->magic=SENSOR_ADAPTIVE_MAGIC;state->version=1;state->detectorVersion=SENSOR_SPECTRUM_VERSION;
        state->lastSeenUnits=nowUnits;return SensorAdaptive_Save(bus,state);
    }
    if(state->valid>1U||state->bank>1U)return 0;
    if(nowUnits<state->lastSeenUnits || state->detectorVersion!=SENSOR_SPECTRUM_VERSION) {
        /* Clock/configuration reset: do not postpone the first new full capture. */
        state->valid=0;state->nextPeriodicUnits=0;state->lastSeenUnits=nowUnits;
        state->detectorVersion=SENSOR_SPECTRUM_VERSION;
        return SensorAdaptive_Save(bus,state);
    }
    if(state->valid) {
        SensorAdaptiveFeature reference;
        if(!SensorAdaptive_ReadFeature(bus,SensorAdaptive_Bank(state->bank),&reference) ||
           reference.crc!=state->featureCrc || reference.session!=state->referenceSession ||
           reference.sequence!=state->referenceSequence || reference.rawCrc!=state->referenceRawCrc) {
            state->valid=0;state->nextPeriodicUnits=0;
            return SensorAdaptive_Save(bus,state);
        }
    }
    return 1;
}

/* Analysis is complete before this routine. All candidate bands/result are
 * persisted before the acquisition journal is armed; no pending metrics or
 * waveform becomes the reference here. */
static inline int SensorAdaptive_Prepare(I2C_HandleTypeDef *bus,SensorAdaptiveState *state,
        const SensorSpectrumIO *io,const SensorSpectrumConfig *config,
        const SensorSpectrumResult *result,const CaptureV2Summary *summary,
        uint64_t captureUnits,uint64_t nowUnits,CaptureV2Metrics *metrics,int *full) {
    SensorAdaptiveFeature reference, candidate;
    SensorSpectrumComparison comparison;
    int clockReset=nowUnits<state->lastSeenUnits;
    uint32_t reasons=0;int referenceValid=state->valid && !clockReset && state->referenceSession==summary->identity.session;
    /* A sealed acquisition can outlive a reset of the RTC epoch. Keep its raw
     * identity, but never restore an hourly deadline in the old future epoch. */
    if(captureUnits>nowUnits)captureUnits=nowUnits;
    memset(metrics,0,sizeof(*metrics));metrics->summary=*summary;
    if(referenceValid && (!SensorAdaptive_ReadFeature(bus,SensorAdaptive_Bank(state->bank),&reference) ||
                         reference.crc!=state->featureCrc || reference.result.sensitivity!=result->sensitivity)) {
        referenceValid=0;reasons|=SENSOR_ADAPTIVE_REFERENCE_ERROR;
    }
    if(!referenceValid)reasons|=SENSOR_ADAPTIVE_FIRST;
    if(clockReset || !state->nextPeriodicUnits || captureUnits>=state->nextPeriodicUnits)reasons|=SENSOR_ADAPTIVE_PERIODIC;
    if(referenceValid) {
        int status=SensorSpectrum_Compare(io,config,SENSOR_ADAPTIVE_BANDS_BASE,
            SensorAdaptive_Bank(state->bank)+256UL,result,&reference.result,&comparison);
        if(status!=SENSOR_SPECTRUM_OK)return 0;
        metrics->summary.flags|=CAPTURE_V2_METRICS_REFERENCE_VALID;
        metrics->referenceSession=state->referenceSession;metrics->referenceSequence=state->referenceSequence;
        if(comparison.reasons&SENSOR_SPECTRUM_RMS_RISE)reasons|=SENSOR_ADAPTIVE_RMS;
        if(comparison.reasons&SENSOR_SPECTRUM_SHAPE_CHANGE)reasons|=SENSOR_ADAPTIVE_SHAPE;
        if(comparison.reasons&SENSOR_SPECTRUM_BAND_RISE)reasons|=SENSOR_ADAPTIVE_BAND;
        uint16_t distance=0;
        for(unsigned axis=0;axis<3;++axis)if(comparison.shapeL1Permille[axis]>distance)distance=comparison.shapeL1Permille[axis];
        metrics->anomalyScore=(float)distance/2000.0f;
    }
    if(result->flags&SENSOR_SPECTRUM_CLIPPED)reasons|=SENSOR_ADAPTIVE_CLIPPED;
    for(unsigned axis=0;axis<3;++axis) {
        metrics->rmsAccel[axis]=result->rmsAccelG[axis];
        metrics->rmsVel[axis]=result->rmsVelocityMmS[axis];metrics->peakAccel[axis]=result->peakAccelG[axis];
    }
    metrics->reasonFlags=(uint16_t)reasons;metrics->detectorVersion=SENSOR_SPECTRUM_VERSION;
    memset(&candidate,0,sizeof(candidate));candidate.magic=SENSOR_ADAPTIVE_FEATURE_MAGIC;candidate.version=1;
    candidate.session=summary->identity.session;candidate.sequence=summary->identity.sequence;
    candidate.rawCrc=summary->rawCrc32;candidate.reasons=reasons;candidate.captureUnits=captureUnits;candidate.result=*result;
    if(!SensorAdaptive_BandsCrc(bus,SENSOR_ADAPTIVE_BANDS_BASE,&candidate.bandsCrc))return 0;
    candidate.crc=FRAM_Crc32(&candidate,sizeof(candidate)-4U);
    if(FRAM_WriteVerified(bus,SENSOR_ADAPTIVE_CANDIDATE_BASE,&candidate,sizeof(candidate))!=HAL_OK)return 0;
    if(clockReset){state->valid=0;state->nextPeriodicUnits=0;}
    state->lastSeenUnits=captureUnits;
    if(!SensorAdaptive_Save(bus,state))return 0;
    *full=reasons!=0;return 1;
}

/* Called only for a matching final full-waveform C. Copy-on-write banks plus
 * the alternating state journal make the reference swap atomic across resets.
 * The acquisition journal remains pending until this succeeds. */
static inline int SensorAdaptive_CommitFull(I2C_HandleTypeDef *bus,SensorAdaptiveState *state,
                                           const CaptureV2Summary *summary,uint32_t lsiHz,uint64_t nowUnits) {
    SensorAdaptiveFeature candidate;
    if(!SensorAdaptive_ReadFeature(bus,SENSOR_ADAPTIVE_CANDIDATE_BASE,&candidate) ||
       candidate.session!=summary->identity.session || candidate.sequence!=summary->identity.sequence ||
       candidate.rawCrc!=summary->rawCrc32)return 0;
    int clockReset=nowUnits<state->lastSeenUnits;
    if(!clockReset && state->valid && state->referenceSession==candidate.session &&
       state->referenceSequence==candidate.sequence && state->featureCrc==candidate.crc)return 1;
    SensorAdaptiveState updated=*state;uint8_t block[64];
    if(clockReset)updated.nextPeriodicUnits=0;
    updated.bank=state->valid?(1U-state->bank):0U;
    uint32_t target=SensorAdaptive_Bank(updated.bank);
    for(uint32_t offset=0;offset<SENSOR_SPECTRUM_BANDS_BYTES;offset+=sizeof(block)) {
        SENSOR_ADAPTIVE_SERVICE();
        if(FRAM_ReadData(bus,SENSOR_ADAPTIVE_BANDS_BASE+offset,block,sizeof(block))!=HAL_OK ||
           FRAM_WriteVerified(bus,target+256U+offset,block,sizeof(block))!=HAL_OK)return 0;
    }
    if(FRAM_WriteVerified(bus,target,&candidate,sizeof(candidate))!=HAL_OK)return 0;
    updated.valid=1;updated.referenceSession=candidate.session;updated.referenceSequence=candidate.sequence;
    uint64_t captureUnits=candidate.captureUnits>nowUnits?nowUnits:candidate.captureUnits;
    updated.referenceRawCrc=candidate.rawCrc;updated.featureCrc=candidate.crc;updated.lastSeenUnits=captureUnits;
    uint64_t period=SensorAdaptive_PeriodUnits(lsiHz);if(!period)return 0;
    if(!updated.nextPeriodicUnits || candidate.reasons&(SENSOR_ADAPTIVE_FIRST|SENSOR_ADAPTIVE_REFERENCE_ERROR))
        updated.nextPeriodicUnits=captureUnits+period;
    else if(candidate.reasons&SENSOR_ADAPTIVE_PERIODIC) {
        if(updated.nextPeriodicUnits<=captureUnits)
            updated.nextPeriodicUnits+=((captureUnits-updated.nextPeriodicUnits)/period+1U)*period;
    }
    /* An anomaly-only full does not postpone the periodic deadline. */
    if(!SensorAdaptive_Save(bus,&updated))return 0;
    *state=updated;return 1;
}
#endif
