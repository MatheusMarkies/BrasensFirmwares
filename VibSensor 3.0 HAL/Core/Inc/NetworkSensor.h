#ifndef BRASENS_NETWORK_SENSOR_H
#define BRASENS_NETWORK_SENSOR_H
#include "NetworkAssociation.h"
#include "NetworkPolicy.h"
#include "DeliveryProtocol.h"
#include "CaptureProtocolV2.h"
typedef struct {
    uint32_t (*tick)(void *);
    int (*send)(const uint8_t *,uint16_t,void *);
    uint16_t (*receive)(uint8_t *,uint16_t,void *);
    int (*rssi)(void *);
    void (*service)(void *);
    void *context;
} NetworkSensorIO;
typedef struct {
    NetworkAssociation association;
    uint32_t random,actionDue,joinedAt,probeDue;
    uint8_t balanceTarget[12],balanceVotes;
    uint8_t verified,forceDiscovery,failures,joinFailures,replayPending;
} NetworkSensor;
#define NETWORK_CUSTODY_PENDING 4
static inline int NetworkSensor_Init(NetworkSensor *s,I2C_HandleTypeDef *bus,const uint8_t uid[12],uint32_t now) {
    memset(s,0,sizeof(*s));if(!NetworkAssociation_Init(&s->association,bus,uid))return 0;
    s->random=Network_Crc32(uid,12)^now;s->actionDue=now+NetworkPolicy_Random(&s->random)%3000U;
    s->replayPending=1;return 1;
}
static inline void NetworkSensor_Delay(NetworkSensor *s,const NetworkSensorIO *io,uint32_t base) {
    s->actionDue=io->tick(io->context)+base+NetworkPolicy_Random(&s->random)%1000U;
}
static inline void NetworkSensor_Failure(NetworkSensor *s,const NetworkSensorIO *io) {
    if(++s->failures>=NETWORK_FAILURE_LIMIT) {
        s->verified=0;s->forceDiscovery=1;s->failures=0;NetworkSensor_Delay(s,io,200);
    }
}
static inline int NetworkSensor_Ensure(NetworkSensor *s,I2C_HandleTypeDef *bus,const char key[6],
        const NetworkSensorIO *io,int *restartCapture) {
    *restartCapture=0;
    if(!s->association.ready)return 0;
    if(s->verified)return 1;
    if((int32_t)(io->tick(io->context)-s->actionDue)<0)return 0;
    NetworkAssociationState *a=&s->association.state;
    uint8_t frame[NETWORK_MAX_FRAME];
    if(s->forceDiscovery || a->phase==NETWORK_UNASSOCIATED) {
        if(a->phase) {
            uint16_t bytes=Network_Control(frame,sizeof(frame),NETWORK_RELEASE,a->gateway,a->sensor,a->radioGeneration,NULL,0);
            io->send(frame,bytes,io->context);
        }
        if(!NetworkAssociation_Discover(&s->association,bus))return 0;
        s->replayPending=1;s->joinFailures=0;
        uint16_t bytes=Network_Control(frame,sizeof(frame),NETWORK_DISCOVER,a->gateway,a->sensor,a->radioGeneration,NULL,0);
        if(!io->send(frame,bytes,io->context)){NetworkSensor_Delay(s,io,5000);return 0;}
        uint32_t began=io->tick(io->context);NetworkCandidate candidate={0};
        while((uint32_t)(io->tick(io->context)-began)<NETWORK_DISCOVERY_WINDOW_MS) {
            io->service(io->context);uint16_t received=io->receive(frame,sizeof(frame),io->context);
            if(received)NetworkCandidate_Offer(&candidate,frame,received,a->sensor,a->radioGeneration,io->rssi(io->context));
        }
        if(!candidate.present){NetworkSensor_Delay(s,io,5000);return 0;}
        if(!NetworkAssociation_Select(&s->association,bus,candidate.uid))return 0;
        s->forceDiscovery=0;
    }
    uint16_t bytes=Network_Control(frame,sizeof(frame),NETWORK_JOIN,a->gateway,a->sensor,a->radioGeneration,key,6);
    if(io->send(frame,bytes,io->context)) {
        uint32_t began=io->tick(io->context);
        while((uint32_t)(io->tick(io->context)-began)<NETWORK_JOIN_WINDOW_MS) {
            io->service(io->context);uint16_t received=io->receive(frame,sizeof(frame),io->context);
            if(!Network_For(frame,received,a->gateway,a->sensor,a->radioGeneration))continue;
            if(frame[2]==NETWORK_BUSY)break;
            if(NetworkAssociation_Confirm(&s->association,bus,frame,received)) {
                s->verified=1;s->failures=s->joinFailures=0;*restartCapture=s->replayPending;s->replayPending=0;
                s->joinedAt=io->tick(io->context);s->probeDue=s->joinedAt+NETWORK_BALANCE_INTERVAL_MS+
                    NetworkPolicy_Random(&s->random)%30000U;s->balanceVotes=0;return 1;
            }
        }
    }
    if(++s->joinFailures>=NETWORK_FAILURE_LIMIT){s->forceDiscovery=1;s->joinFailures=0;}
    NetworkSensor_Delay(s,io,1000);return 0;
}
/* Called only between captures. Survey is control traffic; waveform delivery
   and the existing acquisition period are unchanged. No move from one reading. */
static inline int NetworkSensor_CheckBalance(NetworkSensor *s,I2C_HandleTypeDef *bus,
        const NetworkSensorIO *io,int capturePending) {
    uint32_t now=io->tick(io->context);
    if(capturePending||!s->verified||!s->association.ready||
       (uint32_t)(now-s->joinedAt)<NETWORK_BALANCE_STAY_MS||(int32_t)(now-s->probeDue)<0)return 0;
    s->probeDue=now+NETWORK_BALANCE_INTERVAL_MS+NetworkPolicy_Random(&s->random)%30000U;
    NetworkAssociationState *a=&s->association.state;
    uint8_t frame[NETWORK_MAX_FRAME],zero[12]={0},query[4];
    uint32_t nonce=NetworkPolicy_Random(&s->random);Network_Put32(query,nonce);
    uint16_t bytes=Network_Control(frame,sizeof(frame),NETWORK_PROBE,zero,a->sensor,a->radioGeneration,query,4);
    if(!io->send(frame,bytes,io->context)){s->balanceVotes=0;return 0;}
    uint32_t began=io->tick(io->context);NetworkCandidate current={0},candidate={0};
    while((uint32_t)(io->tick(io->context)-began)<NETWORK_DISCOVERY_WINDOW_MS) {
        io->service(io->context);uint16_t received=io->receive(frame,sizeof(frame),io->context);
        if(received<44)continue;
        int owner=!memcmp(frame+6,a->gateway,12);
        NetworkCandidate_Status(owner?&current:&candidate,frame,received,a->sensor,a->radioGeneration,
            nonce,io->rssi(io->context),owner);
    }
    if(!current.present||!candidate.present||(uint32_t)candidate.score+NETWORK_BALANCE_IMPROVEMENT>current.score) {
        s->balanceVotes=0;return 0;
    }
    if(!s->balanceVotes||memcmp(s->balanceTarget,candidate.uid,12)) {
        memcpy(s->balanceTarget,candidate.uid,12);s->balanceVotes=1;return 0;
    }
    if(++s->balanceVotes<NETWORK_BALANCE_VOTES)return 0;
    memcpy(zero,a->gateway,12);uint32_t oldGeneration=a->radioGeneration;
    // Persist the new generation/selection before releasing or transmitting.
    s->verified=0;s->balanceVotes=0;
    if(!NetworkAssociation_Discover(&s->association,bus)||
       !NetworkAssociation_Select(&s->association,bus,candidate.uid))return 1;
    bytes=Network_Control(frame,sizeof(frame),NETWORK_RELEASE,zero,a->sensor,oldGeneration,NULL,0);
    io->send(frame,bytes,io->context);
    s->forceDiscovery=0;s->failures=s->joinFailures=s->replayPending=0;s->actionDue=io->tick(io->context);
    return 1; // Foreground re-JOINs the selected target before next acquisition.
}
static inline int NetworkSensor_ReplyValid(const uint8_t *packet,uint16_t length,const uint8_t *reply,uint16_t received) {
    if(packet[1]!=2)return Delivery_AckMatches(reply,received,packet,length)||Delivery_ReplayMatches(reply,received,packet,length);
    if(packet[0]=='M')return CaptureV2_MetricsReceiptMatches(reply,received,packet,length)||
        CaptureV2_AckMatches(reply,received,packet,length,'A');
    if(CaptureV2_AckMatches(reply,received,packet,length,'A')||CaptureV2_AckMatches(reply,received,packet,length,'R'))return 1;
    if(packet[0]=='S' && CaptureV2_Valid(reply,received) && reply[0]=='P') {
        CaptureV2Identity id;CaptureV2_ReadIdentity(reply,received,&id);
        return !memcmp(id.key,packet+2,6) && id.sequence==CaptureV2_U32(packet+8);
    }
    CaptureV2Summary summary;
    return packet[0]=='D' && CaptureV2_ReadD(packet,length,&summary) && CaptureV2_CommitMatches(reply,received,&summary);
}
/* Transport validates both UIDs, persistent generation and the entire logical
   request fingerprint before exposing a raw capture receipt to the caller. */
static inline int NetworkSensor_Exchange(NetworkSensor *s,const uint8_t *packet,uint16_t length,
        const NetworkSensorIO *io,uint8_t reply[24],uint16_t *replyLength) {
    *replyLength=0;
    if(!s->verified || !s->association.ready || !packet || !length || length>NETWORK_MAX_PACKET)return 0;
    NetworkAssociationState *a=&s->association.state;
    uint8_t sentFrame[NETWORK_MAX_FRAME],receivedFrame[NETWORK_MAX_FRAME];
    uint8_t parts=length>NETWORK_PART_SIZE?2U:1U;
    for(uint8_t part=0;part<parts;++part) {
        uint16_t bytes=Network_Data(sentFrame,sizeof(sentFrame),a->gateway,a->sensor,a->radioGeneration,packet,length,part);
        if(!bytes || !io->send(sentFrame,bytes,io->context)){NetworkSensor_Failure(s,io);return 0;}
        uint32_t began=io->tick(io->context);int partial=0,custody=0;
        uint32_t window=part+1<parts?NETWORK_PART_WINDOW_MS:NETWORK_FINAL_WINDOW_MS;
        while((uint32_t)(io->tick(io->context)-began)<window) {
            io->service(io->context);uint16_t received=io->receive(receivedFrame,sizeof(receivedFrame),io->context);
            if(!Network_For(receivedFrame,received,a->gateway,a->sensor,a->radioGeneration))continue;
            if(receivedFrame[2]==NETWORK_BUSY) {
                if(receivedFrame[40]==NETWORK_BUSY_NOT_JOINED){s->verified=0;s->joinFailures=0;NetworkSensor_Delay(s,io,200);return 0;}
                break;
            }
            if(!Network_SamePacket(sentFrame,receivedFrame))continue;
            if(part+1<parts) {
                if(receivedFrame[2]==NETWORK_PART_ACK){partial=1;break;}
                continue;
            }
            if(receivedFrame[2]!=NETWORK_RECEIPT || !NetworkSensor_ReplyValid(packet,length,receivedFrame+40,receivedFrame[5]))continue;
            int finalRequired=packet[1]==2 && (packet[0]=='S'||packet[0]=='D'||packet[0]=='M');
            if(finalRequired && receivedFrame[5]==8 && receivedFrame[40]=='A'){custody=1;s->failures=0;continue;}
            memcpy(reply,receivedFrame+40,receivedFrame[5]);*replyLength=receivedFrame[5];s->failures=0;return 1;
        }
        if(part+1<parts && partial)continue;
        if(custody){s->failures=0;return NETWORK_CUSTODY_PENDING;}
        NetworkSensor_Failure(s,io);return 0;
    }
    return 0;
}
#endif
