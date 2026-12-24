#include "test_network_runtime.c"
#include "ServerReplyV2.h"
/* Reference export across production transport/queue/JSON codecs. Session 1 is
   a fixture provision; real HTTP P/C responses are checked by bridge_proof.
   This export does not emulate the wall-clock modem or capture journal loop. */
NetworkSensor bridgeSensors[3];
char bridgeJson[1700],bridgeBody[1024];
uint8_t bridgePacket[252],bridgeHeader[40];
uint32_t bridgePacketLength,bridgeResult,bridgeStage,bridgeIndex,bridgeMoved,bridgeReplay;
int32_t bridgeDetail;
uint32_t bridgeRawCrc[3];
static const char bridgeKeys[3][6]={"BR001","BR002","BR003"};
static int bridge_emit(void) {
    for(unsigned board=0;board<2;++board)if(queues[board].state.count) {
        FramQueueRecord first,second;uint16_t length;uint8_t records=1;
        if(!FramQueue_Peek(&queues[board],&buses[board],&first))return -1;
        uint16_t n=FramQueue_FrameLength(first.bytes,sizeof(first.bytes));
        memcpy(bridgeHeader,first.bytes,40);bridgePacketLength=0;
        if(first.bytes[2]==NETWORK_JOIN) {
            if(!NetworkHttp_Join(first.bytes,n,bridgeJson,sizeof(bridgeJson)))return -2;
        } else {
            if(first.bytes[4]==2) {
                if(!FramQueue_PeekAt(&queues[board],&buses[board],1,&second))return -1;
                memcpy(bridgeHeader,second.bytes,40);records=2;
                length=Network_Assemble(first.bytes,n,second.bytes,FramQueue_FrameLength(second.bytes,252),bridgePacket);
            } else length=Network_Assemble(first.bytes,n,NULL,0,bridgePacket);
            if(!length||!CaptureV2_Json(bridgePacket,length,bridgeJson,sizeof(bridgeJson)))return -3;
            char identity[20];Network_CompactUid(identity,gatewayUid[board]);
            if(!MainboardHealth_Envelope(bridgeJson,sizeof(bridgeJson),identity)||
               !NetworkHttp_Metadata(bridgeJson,sizeof(bridgeJson),bridgeHeader))return -4;
            bridgePacketLength=length;
        }
        // Fixture drain bounds the export. Production removal still requires
        // HTTP status/proof; actual status/proofs are checked in Java and ARM.
        if(!FramQueue_RemoveMany(&queues[board],&buses[board],records,0))return -5;
        return 1;
    }
    return 0;
}
static int bridge_exchange(unsigned sensor,const uint8_t *packet,uint16_t length) {
    uint8_t reply[24];uint16_t size;receivedCount=0;
    int result=exchange(&bridgeSensors[sensor],packet,length,reply,&size);
    return result==NETWORK_CUSTODY_PENDING||(result==1&&reply[0]=='A');
}
static uint16_t bridge_vibration(unsigned sensor,unsigned start,uint8_t packet[252]) {
    int16_t xyz[38*3];unsigned end=start+38<4096?start+38:4096;
    for(unsigned i=start;i<end;++i)for(unsigned axis=0;axis<3;++axis)
        xyz[(i-start)*3+axis]=(int16_t)(((int)(i%127)-63)*(int)(axis+1)+(int)sensor);
    CaptureV2Identity id={0};memcpy(id.key,bridgeKeys[sensor],6);id.session=id.sequence=1;
    return CaptureV2_MakeV(packet,252,&id,4096,(uint16_t)start,xyz);
}
static int bridge_summary(unsigned sensor,uint8_t packet[252]) {
    CaptureV2Summary summary={0};memcpy(summary.identity.key,bridgeKeys[sensor],6);
    summary.identity.session=summary.identity.sequence=1;summary.flags=3;summary.samples=4096;
    summary.sampleRate=3200;summary.sensitivity=4096;summary.temperature=47.25f;summary.battery=72.5f;
    summary.rawCrc32=bridgeRawCrc[sensor]^0xffffffffUL;return CaptureV2_MakeD(packet,252,&summary);
}
void bridge_setup(void) {
    reset();bridgeResult=0;bridgeStage=bridgeIndex=bridgeMoved=bridgeReplay=0;
    for(unsigned i=0;i<3;++i) {
        bridgeRawCrc[i]=0xffffffffUL;
        if(!NetworkSensor_Init(&bridgeSensors[i],&buses[i+2],sensorUid[i],tick)){bridgeResult=2;return;}
        int associated=0,replay;
        for(unsigned attempt=0;attempt<10&&!associated;++attempt) {
            tick=bridgeSensors[i].actionDue;receivedCount=0;
            associated=NetworkSensor_Ensure(&bridgeSensors[i],&buses[i+2],bridgeKeys[i],&io,&replay);
        }
        if(!associated){bridgeResult=3;return;}
    }
}
void bridge_next(void) {
    bridgeResult=0;
    for(unsigned pass=0;pass<4;++pass) {
        int queued=bridge_emit();if(queued){bridgeDetail=queued;bridgeResult=queued==1?1:2;return;}
        uint8_t packet[252];uint16_t length;
        if(bridgeStage==0) { // All JOINs drained; provision three independent sessions.
            if(bridgeIndex==3){bridgeStage=1;bridgeIndex=0;continue;}
            unsigned sensor=bridgeIndex++;if(!CaptureV2_MakeS(packet,252,bridgeKeys[sensor],0)||
                !bridge_exchange(sensor,packet,16)){bridgeResult=4;return;}
        } else if(bridgeStage==1) {
            if(bridgeIndex==108*3){bridgeStage=2;bridgeIndex=0;continue;}
            unsigned sensor=bridgeIndex%3,start=(bridgeIndex/3)*38;
            if(bridgeIndex==30*3&&!bridgeMoved) {
                NetworkSensor *s=&bridgeSensors[0];enabled[owner(s)]=0;
                for(unsigned i=0;i<NETWORK_FAILURE_LIMIT;++i)NetworkSensor_Failure(s,&io);
                tick=s->actionDue;receivedCount=0;int replay;
                if(!NetworkSensor_Ensure(s,&buses[2],bridgeKeys[0],&io,&replay)||!replay||owner(s)!=1){bridgeResult=5;return;}
                enabled[0]=enabled[1]=1;bridgeMoved=1;continue; // Export new owner's durable JOIN.
            }
            if(bridgeIndex==30*3&&!bridgeReplay) {
                length=bridge_vibration(0,0,packet);if(!bridge_exchange(0,packet,length)){bridgeResult=6;return;}
                bridgeReplay=1;continue;
            }
            length=bridge_vibration(sensor,start,packet);
            if(!bridge_exchange(sensor,packet,length)){bridgeResult=7;return;}
            bridgeRawCrc[sensor]=CaptureV2_CrcUpdate(bridgeRawCrc[sensor],packet+22,length-22);++bridgeIndex;
        } else if(bridgeStage==2) {
            if(bridgeIndex==3){bridgeStage=3;continue;}
            unsigned sensor=bridgeIndex++;
            if(!bridge_summary(sensor,packet)||!bridge_exchange(sensor,packet,36)){bridgeResult=8;return;}
        } else if(bridgeStage==3) {
            // Late replay by the old forwarder tests backend owner monotonicity.
            if(!bridge_summary(0,packet)){bridgeResult=9;return;}uint8_t frame[252];
            length=Network_Data(frame,252,gatewayUid[0],sensorUid[0],1,packet,36,0);
            if(!NetworkGateway_Handle(&gateways[0],&queues[0],&buses[0],frame,length,tick,gatewaySend,NULL)){
                bridgeResult=10;return;
            }
            bridgeStage=4;
        } else return;
    }
    bridgeResult=11;
}
void bridge_proof(void) {
    uint8_t native[24],wrapped[68];bridgeResult=0;
    uint16_t length=ServerReplyV2_Make(bridgePacket,(uint16_t)bridgePacketLength,bridgeBody,strlen(bridgeBody),native,sizeof(native));
    if(!length)return;
    uint16_t bytes=Network_Reply(wrapped,sizeof(wrapped),bridgeHeader,NETWORK_RECEIPT,native,(uint8_t)length);
    if(Network_For(wrapped,bytes,bridgeHeader+6,bridgeHeader+18,Network_U32(bridgeHeader+30))&&
       NetworkSensor_ReplyValid(bridgePacket,(uint16_t)bridgePacketLength,native,length))bridgeResult=1;
}
