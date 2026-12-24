#ifndef BRASENS_NETWORK_POLICY_H
#define BRASENS_NETWORK_POLICY_H
#include "NetworkProtocol.h"
#define NETWORK_DISCOVERY_WINDOW_MS 1800UL
#define NETWORK_JOIN_WINDOW_MS 2500UL
#define NETWORK_PART_WINDOW_MS 1500UL
#define NETWORK_FINAL_WINDOW_MS 5000UL
#define NETWORK_FAILURE_LIMIT 3U
#define NETWORK_BUSY_NOT_JOINED 2U
#define NETWORK_BALANCE_INTERVAL_MS 900000UL
#define NETWORK_BALANCE_STAY_MS 900000UL
#define NETWORK_BALANCE_IMPROVEMENT 250U
#define NETWORK_BALANCE_VOTES 2U
typedef struct { uint8_t uid[12];uint16_t score;int16_t rssi;uint8_t present; } NetworkCandidate;
static inline uint16_t NetworkPolicy_Score(uint16_t free,uint16_t capacity,uint16_t active,uint16_t limit,int rssi) {
    uint32_t storage=(uint32_t)(capacity-free)*1000U/capacity,associations=(uint32_t)active*1000U/limit;
    uint32_t score=storage>associations?storage:associations;
    if(rssi<-100)score+=(uint32_t)(-100-rssi)*10U;
    return (uint16_t)(score>65535U?65535U:score);
}
static inline void NetworkCandidate_Rank(NetworkCandidate *best,const uint8_t gateway[12],uint16_t score,int rssi) {
    if(best->present && (score>best->score || (score==best->score && rssi<best->rssi) ||
       (score==best->score && rssi==best->rssi && memcmp(gateway,best->uid,12)>=0)))return;
    memcpy(best->uid,gateway,12);best->score=score;best->rssi=(int16_t)rssi;best->present=1;
}
/* Load is the greater of occupied storage and active association fractions.
   Decoded links below -100 dBm get a gradual penalty, not a hard rejection.
   This is a pilot selection policy; RF/latency must be measured in the factory. */
static inline int NetworkCandidate_Offer(NetworkCandidate *best,const uint8_t *frame,uint16_t length,
        const uint8_t sensor[12],uint32_t generation,int rssi) {
    if(!Network_Valid(frame,length) || frame[2]!=NETWORK_OFFER || memcmp(frame+18,sensor,12) ||
       Network_U32(frame+30)!=generation)return 0;
    uint16_t free=Network_U16(frame+40),capacity=Network_U16(frame+42),active=Network_U16(frame+44),limit=Network_U16(frame+46);
    if(!capacity || free<2 || free>capacity || !limit || active>=limit)return 0;
    NetworkCandidate_Rank(best,frame+6,NetworkPolicy_Score(free,capacity,active,limit,rssi),rssi);return 1;
}
/* Survey responses echo a fresh nonce. Target load includes this sensor's
   projected membership; the current owner may report full storage/membership. */
static inline int NetworkCandidate_Status(NetworkCandidate *best,const uint8_t *frame,uint16_t length,
        const uint8_t sensor[12],uint32_t generation,uint32_t nonce,int rssi,int current) {
    if(!Network_Valid(frame,length)||frame[2]!=NETWORK_STATUS||memcmp(frame+18,sensor,12)||
       Network_U32(frame+30)!=generation||Network_U32(frame+40)!=nonce)return 0;
    uint16_t free=Network_U16(frame+44),capacity=Network_U16(frame+46),active=Network_U16(frame+48),limit=Network_U16(frame+50);
    if(!capacity||free>capacity||!limit||active>limit||(!current&&(free<2||active>=limit)))return 0;
    NetworkCandidate_Rank(best,frame+6,NetworkPolicy_Score(free,capacity,(uint16_t)(active+(current?0:1)),limit,rssi),rssi);return 1;
}
static inline uint32_t NetworkPolicy_Random(uint32_t *state) {
    if(!*state)*state=0x6d2b79f5UL;
    *state^=*state<<13;*state^=*state>>17;*state^=*state<<5;return *state;
}
/* SX1276 HF-port PacketRSSI and signed quarter-dB SNR (datasheet 3.5.5).
   A frontend calibration can refine this estimate; it is used for ranking. */
static inline int NetworkPolicy_Rssi915(uint8_t packetRssi,int8_t packetSnr) {
    return -157+packetRssi+(packetSnr<0?packetSnr/4:0);
}
#endif
