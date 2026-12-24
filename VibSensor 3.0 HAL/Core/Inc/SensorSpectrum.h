#ifndef SENSOR_SPECTRUM_H
#define SENSOR_SPECTRUM_H

/* HAL-independent post-capture analysis. XYZ raw samples are three little-endian
 * int16 values. Eight non-overlapping 512-point periodic Hann windows cover all
 * 4096 samples at 3200 Hz. The resulting Welch estimate has 6.25 Hz spacing;
 * it is not a replacement for the server's 4096-point waveform spectrum.
 *
 * RAM: one caller-owned 512-byte workspace and one <=160-byte result. No heap,
 * mutable globals, or full-reference RAM copy. FRAM: two separate 4096-byte
 * scratch areas and 768-byte output bands. All ranges must be disjoint from raw
 * capture, each other, and existing CRC/journal/network records. The caller
 * preserves the reference bands/result belonging to the last FULL ACK only.
 * Never use a pending or metrics-only capture as the reference.
 *
 * Callback success is nonzero. yield services the watchdog/scheduler after every
 * bounded bus transaction; it must not sleep awaiting an unrelated interrupt.
 * Analysis runs after acquisition and never changes its sampling rate/timing.
 */
#include <stdint.h>
#include <stddef.h>
#include <string.h>
#include <math.h>

#define SENSOR_SPECTRUM_VERSION 1U
#define SENSOR_SPECTRUM_N 512U
#define SENSOR_SPECTRUM_SAMPLES 4096U
#define SENSOR_SPECTRUM_RATE 3200U
#define SENSOR_SPECTRUM_BANDS 64U
#define SENSOR_SPECTRUM_SCRATCH_BYTES (SENSOR_SPECTRUM_N * 8U)
#define SENSOR_SPECTRUM_BANDS_BYTES (3U * SENSOR_SPECTRUM_BANDS * 4U)
#define SENSOR_SPECTRUM_CLIPPED 1U

typedef int (*SensorSpectrumRead)(uint32_t, void *, uint16_t, void *);
typedef int (*SensorSpectrumWrite)(uint32_t, const void *, uint16_t, void *);
typedef void (*SensorSpectrumYield)(void *);
typedef struct {
    SensorSpectrumRead read;
    SensorSpectrumWrite write;
    SensorSpectrumYield yield;
    void *context;
} SensorSpectrumIO;
typedef struct { int32_t re, im; } SensorSpectrumComplex;
typedef union {
    SensorSpectrumComplex complex[64];
    uint64_t power[64];
    uint8_t bytes[512];
} SensorSpectrumWorkspace;

typedef struct {
    uint32_t version, samples, sampleRate, sensitivity, flags;
    uint16_t fftSize, bandCount;
    float meanRaw[3], rmsAccelG[3], rmsVelocityMmS[3], peakAccelG[3], crestFactor[3];
    uint16_t dominantBin[3][3], clipped[3];
    float dominantPowerG2[3][3];
} SensorSpectrumResult;

/* Band output is little-endian IEEE float32 mean-square acceleration, g^2.
 * Band b covers [25*b,25*(b+1)) Hz; band 63 also includes Nyquist (1600 Hz).
 * DC bin is excluded. Window means are removed. There is no resolution below
 * 6.25 Hz. Velocity integrates one-sided PSD bins with centres 10..1000 Hz,
 * using a/(2*pi*f), and reports mm/s. Acceleration RMS and peak use all raw
 * samples after capture-wide mean removal, independently of the PSD estimate.
 */
typedef struct {
    uint32_t sensitivity;             /* raw counts/g, normally 4096 at +/-8g */
    uint16_t rmsRisePermille;          /* 1250 = +25%; zero disables */
    uint16_t shapeL1Permille;          /* 0..2000; zero disables */
    uint16_t bandRisePermille;         /* energy ratio; zero disables */
    uint8_t minimumRisingBands;
    uint8_t reserved;
    float minimumRmsG, minimumBandPowerG2;
} SensorSpectrumConfig;

enum {
    SENSOR_SPECTRUM_OK=0, SENSOR_SPECTRUM_BAD_ARGUMENT=1,
    SENSOR_SPECTRUM_IO_ERROR=2, SENSOR_SPECTRUM_BAD_REFERENCE=3
};
enum {
    SENSOR_SPECTRUM_RMS_RISE=1U, SENSOR_SPECTRUM_SHAPE_CHANGE=2U,
    SENSOR_SPECTRUM_BAND_RISE=4U
};
typedef struct {
    uint32_t reasons;
    uint16_t rmsRatioPermille[3], shapeL1Permille[3];
    uint8_t risingBands[3], changedAxes;
} SensorSpectrumComparison;

static inline SensorSpectrumConfig SensorSpectrum_DefaultConfig(uint32_t sensitivity) {
    SensorSpectrumConfig c;
    memset(&c,0,sizeof(c));c.sensitivity=sensitivity;
    c.rmsRisePermille=1250;c.shapeL1Permille=400;
    /* Individual Welch bands fluctuate even at constant broadband RMS. Enable
     * per-band ratios only after tuning against normal machine recordings. */
    c.bandRisePermille=0;
    c.minimumRisingBands=2;c.minimumRmsG=0.002f;
    c.minimumBandPowerG2=0.000001f;
    return c;
}

/* Quarter-wave Q31 cosine, generated from cos(2*pi*k/512), k=0..128. */
static const int32_t SensorSpectrum_CosQuarter[129] = {
    2147483647,2147321945,2146836865,2146028479,2144896909,2143442325,2141664947,2139565042,
    2137142926,2134398965,2131333571,2127947205,2124240379,2120213650,2115867625,2111202958,
    2106220351,2100920555,2095304369,2089372637,2083126253,2076566159,2069693341,2062508835,
    2055013722,2047209132,2039096240,2030676268,2021950483,2012920200,2003586778,1993951624,
    1984016188,1973781966,1963250500,1952423376,1941302224,1929888719,1918184580,1906191569,
    1893911493,1881346201,1868497585,1855367580,1841958164,1828271355,1814309215,1800073848,
    1785567395,1770792043,1755750016,1740443580,1724875039,1709046738,1692961061,1676620431,
    1660027308,1643184190,1626093615,1608758157,1591180425,1573363067,1555308767,1537020243,
    1518500249,1499751575,1480777044,1461579513,1442161874,1422527050,1402677999,1382617710,
    1362349204,1341875532,1321199780,1300325059,1279254515,1257991319,1236538675,1214899812,
    1193077990,1171076495,1148898640,1126547765,1104027236,1081340445,1058490807,1035481765,
    1012316784,988999351,965532978,941921200,918167571,894275670,870249095,846091463,
    821806413,797397602,772868706,748223418,723465451,698598533,673626408,648552837,
    623381597,598116478,572761285,547319836,521795963,496193509,470516330,444768293,
    418953276,393075166,367137860,341145265,315101294,289009871,262874923,236700388,
    210490206,184248325,157978697,131685278,105372028,79042909,52701887,26352928,
    0
};
static inline int32_t SensorSpectrum_Cos(uint16_t phase) {
    phase&=511U;
    if(phase<=128U)return SensorSpectrum_CosQuarter[phase];
    if(phase<=256U)return -SensorSpectrum_CosQuarter[256U-phase];
    if(phase<=384U)return -SensorSpectrum_CosQuarter[phase-256U];
    return SensorSpectrum_CosQuarter[512U-phase];
}
static inline int32_t SensorSpectrum_MulQ31(int32_t x,int32_t y) {
    int64_t p=(int64_t)x*y;
    return (int32_t)(p>=0?(p+1073741824)/2147483648LL:-((-p+1073741824)/2147483648LL));
}
static inline uint16_t SensorSpectrum_Reverse(uint16_t x) {
    uint16_t r=0;for(unsigned i=0;i<9;++i){r=(uint16_t)((r<<1)|(x&1U));x>>=1;}
    return r;
}
static inline int SensorSpectrum_Read(const SensorSpectrumIO *io,uint32_t address,void *out,uint16_t size) {
    int ok=io->read(address,out,size,io->context);
    if(io->yield)io->yield(io->context);
    return ok;
}
static inline int SensorSpectrum_Write(const SensorSpectrumIO *io,uint32_t address,const void *data,uint16_t size) {
    int ok=io->write(address,data,size,io->context);
    if(io->yield)io->yield(io->context);
    return ok;
}
static inline int SensorSpectrum_Overlap(uint32_t a,uint32_t na,uint32_t b,uint32_t nb) {
    return (uint64_t)a<(uint64_t)b+nb && (uint64_t)b<(uint64_t)a+na;
}
static inline int16_t SensorSpectrum_Raw(const uint8_t *p) {
    uint16_t u=(uint16_t)p[0]|((uint16_t)p[1]<<8);
    return (int16_t)u;
}
static inline void SensorSpectrum_Butterfly(SensorSpectrumComplex *a,SensorSpectrumComplex *b,uint16_t phase) {
    int32_t re=(a->re-b->re)/2,im=(a->im-b->im)/2;
    a->re=(a->re+b->re)/2;a->im=(a->im+b->im)/2;
    int32_t c=SensorSpectrum_Cos(phase),s=SensorSpectrum_Cos((uint16_t)(phase-128U));
    /* DIF forward FFT: (a-b)*exp(-j*phase), normalized 1/2 per stage. */
    b->re=SensorSpectrum_MulQ31(re,c)+SensorSpectrum_MulQ31(im,s);
    b->im=SensorSpectrum_MulQ31(im,c)-SensorSpectrum_MulQ31(re,s);
}
static inline int SensorSpectrum_Fft(const SensorSpectrumIO *io,uint32_t scratch,SensorSpectrumWorkspace *w) {
    for(uint16_t span=512;span>=128;span>>=1) {
        uint16_t half=span/2;
        for(uint16_t base=0;base<512;base+=span)for(uint16_t j=0;j<half;j+=32) {
            if(!SensorSpectrum_Read(io,scratch+(uint32_t)(base+j)*8,w->complex,256) ||
               !SensorSpectrum_Read(io,scratch+(uint32_t)(base+j+half)*8,w->complex+32,256))return 0;
            for(uint16_t i=0;i<32;++i)SensorSpectrum_Butterfly(w->complex+i,w->complex+32+i,(uint16_t)((j+i)*(512/span)));
            if(!SensorSpectrum_Write(io,scratch+(uint32_t)(base+j)*8,w->complex,256) ||
               !SensorSpectrum_Write(io,scratch+(uint32_t)(base+j+half)*8,w->complex+32,256))return 0;
        }
    }
    for(uint16_t block=0;block<512;block+=64) {
        if(!SensorSpectrum_Read(io,scratch+(uint32_t)block*8,w,512))return 0;
        for(uint16_t span=64;span>=2;span>>=1) {
            uint16_t half=span/2;
            for(uint16_t base=0;base<64;base+=span)for(uint16_t j=0;j<half;++j)
                SensorSpectrum_Butterfly(w->complex+base+j,w->complex+base+j+half,(uint16_t)(j*(512/span)));
        }
        if(!SensorSpectrum_Write(io,scratch+(uint32_t)block*8,w,512))return 0;
    }
    return 1;
}
static inline int SensorSpectrum_Accumulate(const SensorSpectrumIO *io,uint32_t scratch,uint32_t energies,SensorSpectrumWorkspace *w) {
    for(uint16_t base=0;base<512;base+=32) {
        uint64_t *power=(uint64_t *)(void *)(w->bytes+256);
        if(!SensorSpectrum_Read(io,scratch+(uint32_t)base*8,w,256) ||
           !SensorSpectrum_Read(io,energies+(uint32_t)base*8,power,256))return 0;
        for(uint16_t j=0;j<32;++j) {
            uint16_t bin=SensorSpectrum_Reverse((uint16_t)(base+j));
            if(bin<=256U) {
                int64_t re=w->complex[j].re,im=w->complex[j].im;
                uint64_t p=(uint64_t)(re*re+im*im);
                if(bin && bin<256U)p*=2U;
                power[j]+=p;
            }
        }
        if(!SensorSpectrum_Write(io,energies+(uint32_t)base*8,power,256))return 0;
    }
    return 1;
}
static inline void SensorSpectrum_InsertPeak(uint64_t p,uint16_t bin,uint64_t best[3],uint16_t bins[3]) {
    for(unsigned i=0;i<3;++i)if(p>best[i]) {
        for(unsigned j=2;j>i;--j){best[j]=best[j-1];bins[j]=bins[j-1];}
        best[i]=p;bins[i]=bin;break;
    }
}

static inline int SensorSpectrum_Analyze(const SensorSpectrumIO *io,const SensorSpectrumConfig *config,
        uint32_t rawBase,uint32_t fftScratch,uint32_t energyScratch,uint32_t bandsBase,
        SensorSpectrumWorkspace *w,SensorSpectrumResult *result) {
    if(!io || !io->read || !io->write || !config || !config->sensitivity || !w || !result)return SENSOR_SPECTRUM_BAD_ARGUMENT;
    uint32_t addresses[4]={rawBase,fftScratch,energyScratch,bandsBase};
    uint32_t sizes[4]={4096U*6U,4096U,4096U,SENSOR_SPECTRUM_BANDS_BYTES};
    for(unsigned a=0;a<4;++a) {
        if((uint64_t)addresses[a]+sizes[a]>0x100000000ULL)return SENSOR_SPECTRUM_BAD_ARGUMENT;
        for(unsigned b=a+1;b<4;++b)if(SensorSpectrum_Overlap(addresses[a],sizes[a],addresses[b],sizes[b]))return SENSOR_SPECTRUM_BAD_ARGUMENT;
    }
    memset(result,0,sizeof(*result));
    result->samples=4096;result->sampleRate=3200;
    result->sensitivity=config->sensitivity;result->fftSize=512;result->bandCount=64;
    const float accelScale=1.0f/(float)config->sensitivity;
    for(unsigned axis=0;axis<3;++axis) {
        int64_t total=0;uint64_t totalSquares=0;
        int32_t minimum=32767,maximum=-32768;
        memset(w,0,sizeof(*w));
        for(unsigned j=0;j<4096;j+=512)if(!SensorSpectrum_Write(io,energyScratch+j,w,512))return SENSOR_SPECTRUM_IO_ERROR;
        for(unsigned window=0;window<8;++window) {
            int32_t sum=0;
            for(unsigned first=0;first<512;first+=32) {
                if(!SensorSpectrum_Read(io,rawBase+(window*512U+first)*6U,w->bytes+256,192))return SENSOR_SPECTRUM_IO_ERROR;
                for(unsigned i=0;i<32;++i) {
                    int32_t x=SensorSpectrum_Raw(w->bytes+256+i*6U+axis*2U);
                    sum+=x;total+=x;totalSquares+=(uint64_t)((int64_t)x*x);
                    if(x<minimum)minimum=x;
                    if(x>maximum)maximum=x;
                    if(x==-32768 || x==32767)++result->clipped[axis];
                }
            }
            int32_t meanQ12=(int32_t)(((int64_t)sum*4096)/512);
            for(unsigned first=0;first<512;first+=32) {
                if(!SensorSpectrum_Read(io,rawBase+(window*512U+first)*6U,w->bytes+256,192))return SENSOR_SPECTRUM_IO_ERROR;
                for(unsigned i=0;i<32;++i) {
                    int32_t x=SensorSpectrum_Raw(w->bytes+256+i*6U+axis*2U);
                    int32_t hann=(int32_t)((2147483647LL-SensorSpectrum_Cos((uint16_t)(first+i)))/2);
                    w->complex[i].re=SensorSpectrum_MulQ31(x*4096-meanQ12,hann);w->complex[i].im=0;
                }
                if(!SensorSpectrum_Write(io,fftScratch+first*8U,w,256))return SENSOR_SPECTRUM_IO_ERROR;
            }
            if(!SensorSpectrum_Fft(io,fftScratch,w) || !SensorSpectrum_Accumulate(io,fftScratch,energyScratch,w))return SENSOR_SPECTRUM_IO_ERROR;
        }
        float mean=(float)total/4096.0f;
        /* Divide before conversion to float: cancellation near a large DC bias
         * must not erase a small AC variance. Error is <1/4096 raw count^2. */
        uint64_t varianceTimesN=totalSquares-(uint64_t)(total*total)/4096U;
        result->meanRaw[axis]=mean;
        result->rmsAccelG[axis]=sqrtf((float)varianceTimesN/4096.0f)*accelScale;
        float positive=(float)maximum-mean,negative=mean-(float)minimum;
        float peak=(positive>negative?positive:negative)*accelScale;
        result->peakAccelG[axis]=peak;
        result->crestFactor[axis]=result->rmsAccelG[axis]>0?peak/result->rmsAccelG[axis]:0;
        if(result->clipped[axis])result->flags|=SENSOR_SPECTRUM_CLIPPED;
        memset(w,0,sizeof(*w));
        uint64_t before=0,previous=0,best[3]={0,0,0};float velocityPower=0;
        for(uint16_t bin=0;bin<=256;++bin) {
            uint64_t power;
            if(!SensorSpectrum_Read(io,energyScratch+(uint32_t)SensorSpectrum_Reverse(bin)*8U,&power,8))return SENSOR_SPECTRUM_IO_ERROR;
            if(!bin)power=0;
            /* 8 windows and Hann U=3/8: apply /3 after float conversion below,
             * avoiding a 64-bit division helper on Cortex-M0+. */
            if(bin) {
                unsigned band=bin==256U?63U:bin/4U;w->power[band]+=power;
                float frequency=(float)bin*6.25f;
                if(frequency>=10.0f && frequency<=1000.0f)velocityPower+=(float)power/(50331648.0f*frequency*frequency);
            }
            if(bin>=2U && previous>before && previous>=power)
                SensorSpectrum_InsertPeak(previous,(uint16_t)(bin-1U),best,result->dominantBin[axis]);
            before=previous;previous=power;
        }
        if(previous>before)SensorSpectrum_InsertPeak(previous,256,best,result->dominantBin[axis]);
        result->rmsVelocityMmS[axis]=sqrtf(velocityPower)*(9806.65f/(6.28318530718f*(float)config->sensitivity));
        for(unsigned j=0;j<3;++j)result->dominantPowerG2[axis][j]=(float)best[j]*(accelScale*accelScale/50331648.0f);
        /* Forward in-place shrinking is safe: each float precedes unread u64s. */
        for(unsigned band=0;band<64;++band) {
            float power=(float)w->power[band]*(accelScale*accelScale/50331648.0f);
            memcpy(w->bytes+band*4U,&power,4);
        }
        if(!SensorSpectrum_Write(io,bandsBase+axis*256U,w,256))return SENSOR_SPECTRUM_IO_ERROR;
    }
    result->version=SENSOR_SPECTRUM_VERSION;
    return SENSOR_SPECTRUM_OK;
}

static inline uint16_t SensorSpectrum_Permille(float numerator,float denominator) {
    if(denominator<=0)return numerator>0?65535U:1000U;
    float ratio=numerator*1000.0f/denominator;
    return ratio>=65535.0f?65535U:(uint16_t)(ratio+0.5f);
}
static inline int SensorSpectrum_ValidResult(const SensorSpectrumResult *r) {
    if(!r || r->version!=SENSOR_SPECTRUM_VERSION || r->samples!=4096U || r->sampleRate!=3200U ||
       r->fftSize!=512U || r->bandCount!=64U || !r->sensitivity)return 0;
    for(unsigned a=0;a<3;++a)if(!isfinite(r->rmsAccelG[a]) || r->rmsAccelG[a]<0)return 0;
    return 1;
}

/* shapeL1 compares normalized band ENERGY distributions independently of RMS.
 * 0 means identical shape; 2000 means non-overlapping spectra. Thresholds are
 * configurable change heuristics, not a trained fault classifier/diagnosis.
 * With no valid confirmed reference return BAD_REFERENCE; caller sends FULL.
 */
static inline int SensorSpectrum_Compare(const SensorSpectrumIO *io,const SensorSpectrumConfig *config,
        uint32_t currentBandsBase,uint32_t referenceBandsBase,const SensorSpectrumResult *current,
        const SensorSpectrumResult *reference,SensorSpectrumComparison *out) {
    if(!io || !io->read || !config || !out || !isfinite(config->minimumRmsG) ||
       !isfinite(config->minimumBandPowerG2) || config->minimumRmsG<0 ||
       config->minimumBandPowerG2<0)return SENSOR_SPECTRUM_BAD_ARGUMENT;
    memset(out,0,sizeof(*out));
    if(!SensorSpectrum_ValidResult(current) || !SensorSpectrum_ValidResult(reference) ||
       current->sensitivity!=reference->sensitivity)return SENSOR_SPECTRUM_BAD_REFERENCE;
    for(unsigned axis=0;axis<3;++axis) {
        float totals[2]={0,0};
        for(unsigned band=0;band<64;++band) {
            float a,b;
            if(!SensorSpectrum_Read(io,currentBandsBase+axis*256U+band*4U,&a,4) ||
               !SensorSpectrum_Read(io,referenceBandsBase+axis*256U+band*4U,&b,4))return SENSOR_SPECTRUM_IO_ERROR;
            if(!isfinite(a) || !isfinite(b) || a<0 || b<0)return SENSOR_SPECTRUM_BAD_REFERENCE;
            totals[0]+=a;totals[1]+=b;
        }
        if(!isfinite(totals[0]) || !isfinite(totals[1]))return SENSOR_SPECTRUM_BAD_REFERENCE;
        float shape=0;unsigned rises=0;
        for(unsigned band=0;band<64;++band) {
            float a,b;
            if(!SensorSpectrum_Read(io,currentBandsBase+axis*256U+band*4U,&a,4) ||
               !SensorSpectrum_Read(io,referenceBandsBase+axis*256U+band*4U,&b,4))return SENSOR_SPECTRUM_IO_ERROR;
            if(totals[0]>0 && totals[1]>0)shape+=fabsf(a/totals[0]-b/totals[1]);
            if(config->bandRisePermille && a>=config->minimumBandPowerG2 &&
               a*1000.0f>b*(float)config->bandRisePermille)++rises;
        }
        uint32_t reasons=0;
        out->rmsRatioPermille[axis]=SensorSpectrum_Permille(current->rmsAccelG[axis],reference->rmsAccelG[axis]);
        float shapeScore=shape*1000.0f+0.5f;
        out->shapeL1Permille[axis]=(uint16_t)(shapeScore>2000.0f?2000.0f:shapeScore);
        out->risingBands[axis]=(uint8_t)rises;
        if(current->rmsAccelG[axis]>=config->minimumRmsG && config->rmsRisePermille &&
           out->rmsRatioPermille[axis]>config->rmsRisePermille)reasons|=SENSOR_SPECTRUM_RMS_RISE;
        if(current->rmsAccelG[axis]>=config->minimumRmsG && reference->rmsAccelG[axis]>=config->minimumRmsG &&
           config->shapeL1Permille && out->shapeL1Permille[axis]>=config->shapeL1Permille)reasons|=SENSOR_SPECTRUM_SHAPE_CHANGE;
        if(config->bandRisePermille && rises>=(config->minimumRisingBands?config->minimumRisingBands:1U))reasons|=SENSOR_SPECTRUM_BAND_RISE;
        if(reasons)out->changedAxes|=(uint8_t)(1U<<axis);
        out->reasons|=reasons;
    }
    return SENSOR_SPECTRUM_OK;
}

#endif
