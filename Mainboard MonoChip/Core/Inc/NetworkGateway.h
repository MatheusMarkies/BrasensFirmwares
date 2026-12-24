#ifndef BRASENS_NETWORK_GATEWAY_H
#define BRASENS_NETWORK_GATEWAY_H
#include "FramQueue.h"

#define NETWORK_MEMBER_LIMIT 16U
#define NETWORK_OFFER_LIMIT 4U
#define NETWORK_MEMBER_TIMEOUT_MS 3600000UL
#define NETWORK_PART_TIMEOUT_MS 2500UL
#define NETWORK_BUSY_CAPACITY 1U
#define NETWORK_BUSY_NOT_JOINED 2U
#define NETWORK_BUSY_PART 3U
typedef struct {
    uint8_t sensor[12];
    uint32_t generation,lastSeen,session,sequence;
} NetworkMember;
typedef struct { uint8_t sensor[12];uint32_t generation,due,nonce; } NetworkPendingOffer;
typedef struct {
    uint8_t uid[12];
    NetworkMember members[NETWORK_MEMBER_LIMIT];
    NetworkPendingOffer offers[NETWORK_OFFER_LIMIT];
    uint8_t partial[NETWORK_HEADER_SIZE];
    uint32_t partialSince;
    uint16_t partialLength;
} NetworkGateway;
typedef int (*NetworkGatewaySend)(const uint8_t *,uint16_t,void *);
_Static_assert(sizeof(NetworkGateway)<=608,"Gateway network state exceeds RAM budget");
static inline void NetworkGateway_Init(NetworkGateway *g,const uint8_t uid[12]) {
    memset(g,0,sizeof(*g));memcpy(g->uid,uid,12);
}
static inline void NetworkGateway_Expire(NetworkGateway *g,uint32_t now) {
    for(unsigned i=0;i<NETWORK_MEMBER_LIMIT;++i)
        if(g->members[i].generation && (uint32_t)(now-g->members[i].lastSeen)>=NETWORK_MEMBER_TIMEOUT_MS)
            memset(&g->members[i],0,sizeof(g->members[i]));
    if(g->partialLength && (uint32_t)(now-g->partialSince)>=NETWORK_PART_TIMEOUT_MS) g->partialLength=0;
}
static inline unsigned NetworkGateway_Active(const NetworkGateway *g) {
    unsigned count=0;for(unsigned i=0;i<NETWORK_MEMBER_LIMIT;++i)count+=g->members[i].generation!=0;return count;
}
static inline NetworkMember *NetworkGateway_Member(NetworkGateway *g,const uint8_t sensor[12]) {
    for(unsigned i=0;i<NETWORK_MEMBER_LIMIT;++i)
        if(g->members[i].generation && !memcmp(g->members[i].sensor,sensor,12)) return &g->members[i];
    return NULL;
}
static inline int NetworkGateway_Control(NetworkGateway *g,const uint8_t *request,char kind,
        const void *payload,uint8_t payloadLength,NetworkGatewaySend send,void *context) {
    uint8_t out[52];uint16_t bytes=Network_Control(out,sizeof(out),kind,g->uid,request+18,
        Network_U32(request+30),payload,payloadLength);
    return bytes && send(out,bytes,context);
}
static inline int NetworkGateway_Busy(NetworkGateway *g,const uint8_t *request,uint8_t reason,
        NetworkGatewaySend send,void *context) {
    return NetworkGateway_Control(g,request,NETWORK_BUSY,&reason,1,send,context);
}
static inline void NetworkGateway_Schedule(NetworkGateway *g,const uint8_t *request,uint32_t now) {
    unsigned slot=NETWORK_OFFER_LIMIT;
    for(unsigned i=0;i<NETWORK_OFFER_LIMIT;++i) {
        if(g->offers[i].generation && !memcmp(g->offers[i].sensor,request+18,12)) {slot=i;break;}
        if(!g->offers[i].generation && slot==NETWORK_OFFER_LIMIT)slot=i;
    }
    if(slot==NETWORK_OFFER_LIMIT)return; /* A later discovery retries without blocking. */
    uint8_t seed[28];memcpy(seed,g->uid,12);memcpy(seed+12,request+18,16);
    NetworkPendingOffer *offer=&g->offers[slot];memcpy(offer->sensor,request+18,12);
    offer->generation=Network_U32(request+30);offer->due=now+64U+Network_Crc32(seed,sizeof(seed))%1200U;
    offer->nonce=request[2]==NETWORK_PROBE?Network_U32(request+40):0U;
}
static inline void NetworkGateway_Poll(NetworkGateway *g,FramQueue *queue,uint32_t now,
        NetworkGatewaySend send,void *context) {
    NetworkGateway_Expire(g,now);
    for(unsigned i=0;i<NETWORK_OFFER_LIMIT;++i) {
        NetworkPendingOffer *offer=&g->offers[i];
        if(!offer->generation || (int32_t)(now-offer->due)<0)continue;
        uint8_t out[56],capacity[12];uint32_t generation=offer->generation;offer->generation=0;
        unsigned active=NetworkGateway_Active(g);
        uint32_t reserved=g->partialLength?2U:0U;
        uint32_t freeSlots=queue->ready?FRAM_QUEUE_CAPACITY-queue->state.count:0U;
        NetworkMember *member=NetworkGateway_Member(g,offer->sensor);
        int current=offer->nonce&&member&&member->generation==generation;
        if(!current&&(freeSlots<=reserved+1U || active>=NETWORK_MEMBER_LIMIT))continue;
        unsigned offset=offer->nonce?4U:0U;if(offset)Network_Put32(capacity,offer->nonce);
        Network_Put16(capacity+offset,(uint16_t)(freeSlots>reserved?freeSlots-reserved:0U));
        Network_Put16(capacity+offset+2,FRAM_QUEUE_CAPACITY);
        Network_Put16(capacity+offset+4,(uint16_t)active);Network_Put16(capacity+offset+6,NETWORK_MEMBER_LIMIT);
        uint16_t bytes=Network_Control(out,sizeof(out),offer->nonce?NETWORK_STATUS:NETWORK_OFFER,
            g->uid,offer->sensor,generation,capacity,(uint8_t)(8U+offset));
        if(bytes)send(out,bytes,context);
        break; /* One delayed control reply per foreground service opportunity. */
    }
}
static inline void NetworkGateway_CaptureId(const uint8_t *packet,uint32_t *session,uint32_t *sequence) {
    if(packet[1]==2){*session=CaptureV2_U32(packet+8);*sequence=CaptureV2_U32(packet+12);}
    else {*session=0;*sequence=packet[7];}
}
static inline int NetworkGateway_StartPresent(const NetworkMember *member,const uint8_t *packet) {
    if(packet[0]=='S'||(packet[0]=='M'&&packet[1]==2))return 1;
    uint32_t session,sequence;NetworkGateway_CaptureId(packet,&session,&sequence);
    uint16_t start=packet[0]=='V'?Network_U16(packet+(packet[1]==2?18:8)):1U;
    return (packet[0]=='V' && start==0) || (member->sequence==sequence && member->session==session);
}
static inline void NetworkGateway_Remember(NetworkMember *member,const uint8_t *packet) {
    if(packet[0]!='S'&&packet[0]!='M')NetworkGateway_CaptureId(packet,&member->session,&member->sequence);
}
static inline void NetworkGateway_Forget(NetworkGateway *g,const uint8_t *envelope,const uint8_t *packet) {
    NetworkMember *member=NetworkGateway_Member(g,envelope+18);uint32_t session,sequence;
    NetworkGateway_CaptureId(packet,&session,&sequence);
    if(member && member->generation==Network_U32(envelope+30) && member->session==session && member->sequence==sequence)
        member->session=member->sequence=0;
}
static inline int NetworkGateway_Receipt(const uint8_t *request,const uint8_t *packet,uint16_t length,char kind,
        NetworkGatewaySend send,void *context) {
    uint8_t ack[8],out[52];DeliveryFrame_Receipt(ack,packet,length,kind);
    uint16_t bytes=Network_Reply(out,sizeof(out),request,NETWORK_RECEIPT,ack,8);
    return bytes && send(out,bytes,context);
}
/* The tentative first part uses the currently free FRAM tail. It is not
   published in the queue journal; K is partial receipt, never packet custody.
   Only its matching second part can append while it is reserved. */
static __attribute__((noinline)) int NetworkGateway_Handle(NetworkGateway *g,FramQueue *queue,I2C_HandleTypeDef *bus,
        const uint8_t *frame,uint16_t length,uint32_t now,NetworkGatewaySend send,void *context) {
    if(!Network_Valid(frame,length))return 0;
    if(frame[2]==NETWORK_DISCOVER||frame[2]==NETWORK_PROBE) {
        NetworkGateway_Expire(g,now);
        NetworkMember *member=NetworkGateway_Member(g,frame+18);
        if(frame[2]==NETWORK_PROBE&&member&&member->generation==Network_U32(frame+30))member->lastSeen=now;
        NetworkGateway_Schedule(g,frame,now);return 1;
    }
    if(memcmp(frame+6,g->uid,12))return 0; /* Before member updates, FRAM, ACK or replay. */
    NetworkGateway_Expire(g,now);
    NetworkMember *member=NetworkGateway_Member(g,frame+18);uint32_t generation=Network_U32(frame+30);
    if(frame[2]==NETWORK_RELEASE) {
        if(member && member->generation==generation)memset(member,0,sizeof(*member));
        if(g->partialLength && !memcmp(g->partial+18,frame+18,16))g->partialLength=0;
        return 1;
    }
    if(frame[2]==NETWORK_JOIN) {
        if(member && member->generation>generation)return NetworkGateway_Busy(g,frame,NETWORK_BUSY_NOT_JOINED,send,context);
        if(!member)for(unsigned i=0;i<NETWORK_MEMBER_LIMIT;++i)if(!g->members[i].generation){member=&g->members[i];break;}
        if(!member || g->partialLength || !queue->ready || !FramQueue_Push(queue,bus,frame,length))
            return NetworkGateway_Busy(g,frame,NETWORK_BUSY_CAPACITY,send,context);
        if(!member->generation)memcpy(member->sensor,frame+18,12);
        member->generation=generation;member->lastSeen=now;
        return NetworkGateway_Control(g,frame,NETWORK_JOINED,NULL,0,send,context);
    }
    if(frame[2]!=NETWORK_DATA)return 0;
    if(!member || member->generation!=generation)return NetworkGateway_Busy(g,frame,NETWORK_BUSY_NOT_JOINED,send,context);
    member->lastSeen=now;
    if(g->partialLength && !Network_SamePacket(g->partial,frame))
        return NetworkGateway_Busy(g,frame,NETWORK_BUSY_PART,send,context);
    FramQueueRecord scratch;
    if(frame[4]==2 && frame[3]==0) {
        if(!queue->ready || queue->state.count>FRAM_QUEUE_CAPACITY-2)
            return NetworkGateway_Busy(g,frame,NETWORK_BUSY_CAPACITY,send,context);
        memset(&scratch,0,sizeof(scratch));memcpy(scratch.bytes,frame,length);
        scratch.crc=FRAM_Crc32(scratch.bytes,sizeof(scratch.bytes));
        if(FRAM_WriteVerified(bus,FramQueue_Address(queue->state.writeIndex),&scratch,sizeof(scratch))!=HAL_OK)return 0;
        if(!g->partialLength)g->partialSince=now;
        memcpy(g->partial,frame,NETWORK_HEADER_SIZE);g->partialLength=length;
        uint8_t reply[44];uint16_t bytes=Network_Reply(reply,sizeof(reply),frame,NETWORK_PART_ACK,NULL,0);
        return bytes && send(reply,bytes,context);
    }
    uint16_t logicalLength;
    if(frame[4]==2) {
        if(!g->partialLength)return NetworkGateway_Busy(g,frame,NETWORK_BUSY_PART,send,context);
        if(FRAM_ReadStruct(bus,FramQueue_Address(queue->state.writeIndex),&scratch,sizeof(scratch))!=HAL_OK ||
           scratch.crc!=FRAM_Crc32(scratch.bytes,sizeof(scratch.bytes)) || !Network_SamePacket(scratch.bytes,frame)) {g->partialLength=0;return 0;}
        logicalLength=Network_Assemble(scratch.bytes,g->partialLength,frame,length,scratch.bytes);
    } else logicalLength=Network_Assemble(frame,length,NULL,0,scratch.bytes);
    if(!logicalLength || !DeliveryFrame_Valid(scratch.bytes,logicalLength)){g->partialLength=0;return 0;}
    if(!NetworkGateway_StartPresent(member,scratch.bytes)) {
        g->partialLength=0;return NetworkGateway_Receipt(frame,scratch.bytes,logicalLength,'R',send,context);
    }
    uint8_t ack[8];DeliveryFrame_Receipt(ack,scratch.bytes,logicalLength,'A');
    uint32_t session=member->session,sequence=member->sequence;
    if(scratch.bytes[0]!='S'&&scratch.bytes[0]!='M')NetworkGateway_CaptureId(scratch.bytes,&session,&sequence);
    /* Re-read the staged envelope after reusing its buffer for the waveform. */
    if(frame[4]==2 && FRAM_ReadStruct(bus,FramQueue_Address(queue->state.writeIndex),&scratch,sizeof(scratch))!=HAL_OK)return 0;
    int saved=FramQueue_PushNetwork(queue,bus,frame[4]==2?scratch.bytes:frame,
        frame[4]==2?g->partialLength:length,frame[4]==2?frame:NULL,frame[4]==2?length:0);
    g->partialLength=0;
    if(!saved)return NetworkGateway_Busy(g,frame,NETWORK_BUSY_CAPACITY,send,context);
    member->session=session;member->sequence=sequence;
    uint8_t reply[52];uint16_t bytes=Network_Reply(reply,sizeof(reply),frame,NETWORK_RECEIPT,ack,8);
    return bytes && send(reply,bytes,context);
}
#endif
