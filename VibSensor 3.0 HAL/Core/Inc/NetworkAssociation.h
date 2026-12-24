#ifndef BRASENS_NETWORK_ASSOCIATION_H
#define BRASENS_NETWORK_ASSOCIATION_H
#include "FRAM.h"
#include "NetworkProtocol.h"

/* Separate journals preserve both capture versions and the raw waveform. */
#define NETWORK_ASSOCIATION_MAGIC 0x4e415331UL
#define NETWORK_ASSOCIATION_BASE (FRAM_MEMORY_SIZE-1536UL)
#define NETWORK_UNASSOCIATED 0U
#define NETWORK_SELECTED 1U
#define NETWORK_ASSOCIATED 2U
typedef struct {
    uint32_t magic,version,generation,radioGeneration,phase;
    uint8_t sensor[12],gateway[12],reserved[208];
    uint32_t crc;
} NetworkAssociationState;
typedef struct { NetworkAssociationState state;uint8_t ready; } NetworkAssociation;
_Static_assert(sizeof(NetworkAssociationState)==256,"Association journal layout");
_Static_assert(NETWORK_ASSOCIATION_BASE>4096UL*6UL+108UL*4UL,"Association overlaps waveform");
static inline int NetworkAssociation_Save(NetworkAssociation *a,I2C_HandleTypeDef *bus) {
    if(FRAM_JournalSave(bus,NETWORK_ASSOCIATION_BASE,&a->state,sizeof(a->state))!=HAL_OK) {
        a->ready=0;return 0; /* No transmission on uncertain durable generation. */
    }
    return 1;
}
static inline int NetworkAssociation_Init(NetworkAssociation *a,I2C_HandleTypeDef *bus,const uint8_t sensor[12]) {
    if(!a || !sensor || !Network_UidValid(sensor)) return 0;
    memset(a,0,sizeof(*a));
    int found=FRAM_JournalLoad(bus,NETWORK_ASSOCIATION_BASE,NETWORK_ASSOCIATION_MAGIC,&a->state,sizeof(a->state));
    if(found<0) return 0;
    if(!found) {
        a->state.magic=NETWORK_ASSOCIATION_MAGIC;a->state.version=1;memcpy(a->state.sensor,sensor,12);
        if(!NetworkAssociation_Save(a,bus)) return 0;
    }
    if(memcmp(a->state.sensor,sensor,12) || a->state.phase>NETWORK_ASSOCIATED ||
       (a->state.phase && (!a->state.radioGeneration || !Network_UidValid(a->state.gateway))) ||
       (!a->state.phase && Network_UidValid(a->state.gateway))) return 0;
    a->ready=1;return 1;
}
/* Persist before sending DISCOVER. Selecting another owner requires a new
   generation; boot can re-JOIN the persisted owner without changing capture ID. */
static inline int NetworkAssociation_Discover(NetworkAssociation *a,I2C_HandleTypeDef *bus) {
    if(!a->ready || a->state.radioGeneration==UINT32_MAX) {a->ready=0;return 0;}
    ++a->state.radioGeneration;a->state.phase=NETWORK_UNASSOCIATED;memset(a->state.gateway,0,12);
    return NetworkAssociation_Save(a,bus);
}
static inline int NetworkAssociation_Select(NetworkAssociation *a,I2C_HandleTypeDef *bus,const uint8_t gateway[12]) {
    if(!a->ready || a->state.phase!=NETWORK_UNASSOCIATED || !a->state.radioGeneration || !Network_UidValid(gateway)) return 0;
    memcpy(a->state.gateway,gateway,12);a->state.phase=NETWORK_SELECTED;
    return NetworkAssociation_Save(a,bus);
}
static inline int NetworkAssociation_Confirm(NetworkAssociation *a,I2C_HandleTypeDef *bus,const uint8_t *reply,uint16_t length) {
    if(!a->ready || !a->state.phase || !Network_For(reply,length,a->state.gateway,a->state.sensor,a->state.radioGeneration)
       || reply[2]!=NETWORK_JOINED) return 0;
    if(a->state.phase==NETWORK_ASSOCIATED) return 1;
    a->state.phase=NETWORK_ASSOCIATED;return NetworkAssociation_Save(a,bus);
}
#endif
