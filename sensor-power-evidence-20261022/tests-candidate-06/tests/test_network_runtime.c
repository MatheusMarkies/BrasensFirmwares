#include "NetworkGateway.h"
#include "NetworkSensor.h"
#include "NetworkHttp.h"
#include "HttpDeliveryV2.h"
#include "MainboardHealth.h"
#include <string.h>
/* Five isolated FRAM images belong to two mainboards and three sensors.
   This fixture tests firmware state transitions, not RF reception/collisions. */
static uint8_t memory[5][FRAM_MEMORY_SIZE];
static I2C_HandleTypeDef buses[5]={{0},{1},{2},{3},{4}};
static int failAfter[5];static unsigned writes[5];
volatile unsigned test_count,failure_line,finished;
volatile unsigned diagnostics[8];
#define CHECK(x) do {if(!(x)){failure_line=__LINE__;return;}} while(0)
HAL_StatusTypeDef HAL_I2C_IsDeviceReady(I2C_HandleTypeDef *bus,uint16_t dev,uint32_t n,uint32_t t) {
    (void)bus;(void)n;(void)t;return dev==0xa0?HAL_OK:HAL_ERROR;
}
HAL_StatusTypeDef HAL_I2C_Mem_Write(I2C_HandleTypeDef *bus,uint16_t dev,uint16_t word,uint16_t mode,uint8_t *data,uint16_t n,uint32_t timeout) {
    (void)timeout;unsigned id=(unsigned)bus->unused;uint32_t address=((uint32_t)(dev&2U)<<15)|word;
    if(id>=5||(dev!=0xa0&&dev!=0xa2)||mode!=I2C_MEMADD_SIZE_16BIT||address+n>FRAM_MEMORY_SIZE||failAfter[id]==0)return HAL_ERROR;
    if(failAfter[id]>0)--failAfter[id];
    ++writes[id];memcpy(memory[id]+address,data,n);return HAL_OK;
}
HAL_StatusTypeDef HAL_I2C_Mem_Read(I2C_HandleTypeDef *bus,uint16_t dev,uint16_t word,uint16_t mode,uint8_t *data,uint16_t n,uint32_t timeout) {
    (void)timeout;unsigned id=(unsigned)bus->unused;uint32_t address=((uint32_t)(dev&2U)<<15)|word;
    if(id>=5||(dev!=0xa0&&dev!=0xa2)||mode!=I2C_MEMADD_SIZE_16BIT||address+n>FRAM_MEMORY_SIZE)return HAL_ERROR;
    memcpy(data,memory[id]+address,n);return HAL_OK;
}
static const uint8_t gatewayUid[2][12]={{1,2,3,4,5,6,7,8,9,10,11,12},{21,22,23,24,25,26,27,28,29,30,31,32}};
static const uint8_t sensorUid[3][12]={{41,42,43,44,45,46,47,48,49,50,51,52},{61,62,63,64,65,66,67,68,69,70,71,72},{81,82,83,84,85,86,87,88,89,90,91,92}};
static NetworkGateway gateways[2];static FramQueue queues[2];
typedef struct {uint8_t bytes[252];uint16_t length;int rssi;} RadioFrame;
static RadioFrame received[16];static unsigned receivedCount;
static uint32_t tick;static int rssi,enabled[2],dropJoined,dropPartial,serverReply;
static int dropStatus[2],invalidStatusNonce,signals[2];
static unsigned sends[2],discoveries,partials,custodies;static uint8_t request[252],logical[252];static uint16_t logicalLength;
static void enqueue(const uint8_t *p,uint16_t n,int signal) {
    if(receivedCount>=16)return;
    RadioFrame *f=&received[receivedCount++];memcpy(f->bytes,p,n);f->length=n;f->rssi=signal;
}
static int gatewaySend(const uint8_t *frame,uint16_t length,void *context) {
    unsigned id=(unsigned)(uintptr_t)context;++sends[id];
    if(frame[2]==NETWORK_STATUS) {
        if(dropStatus[id])return 1;
        if(invalidStatusNonce) {
            uint8_t stale[56],payload[12];memcpy(payload,frame+40,12);Network_Put32(payload,Network_U32(payload)+1U);
            uint16_t n=Network_Control(stale,sizeof(stale),NETWORK_STATUS,frame+6,frame+18,Network_U32(frame+30),payload,12);
            enqueue(stale,n,signals[id]);return 1;
        }
    }
    if(frame[2]==NETWORK_JOINED && dropJoined>0){--dropJoined;return 1;}
    if(frame[2]==NETWORK_PART_ACK){++partials;if(dropPartial)return 1;}
    if(frame[2]==NETWORK_RECEIPT && frame[40]=='A')++custodies;
    enqueue(frame,length,signals[id]);
    if(serverReply && frame[2]==NETWORK_RECEIPT && frame[40]=='A' && logicalLength && logical[1]==2) {
        uint8_t native[24],wrapped[68];uint8_t bytes=0;
        if(logical[0]=='S' && CaptureV2_MakeP(native,sizeof(native),"TEST1",CaptureV2_U32(logical+8),CaptureV2_U32(logical+8)+1U))bytes=20;
        if(logical[0]=='D') {CaptureV2Summary summary;
            if(CaptureV2_ReadD(logical,logicalLength,&summary)&&CaptureV2_MakeC(native,sizeof(native),&summary.identity,summary.rawCrc32))bytes=24;}
        if(bytes){uint16_t n=Network_Reply(wrapped,sizeof(wrapped),request,NETWORK_RECEIPT,native,bytes);enqueue(wrapped,n,-70);}
    }
    return 1;
}
static void reset(void) {
    memset(memory,0xff,sizeof(memory));memset(writes,0,sizeof(writes));
    for(unsigned i=0;i<5;++i)failAfter[i]=-1;
    tick=100;receivedCount=0;rssi=-70;enabled[0]=enabled[1]=1;dropJoined=dropPartial=serverReply=0;
    dropStatus[0]=dropStatus[1]=invalidStatusNonce=0;signals[0]=-70;signals[1]=-75;
    memset(sends,0,sizeof(sends));discoveries=partials=custodies=0;logicalLength=0;
    for(unsigned i=0;i<2;++i){NetworkGateway_Init(&gateways[i],gatewayUid[i]);FramQueue_Init(&queues[i],&buses[i]);}
}
static uint32_t clockTick(void *context){(void)context;return tick;}
static void service(void *context) {
    (void)context;tick+=10;
    for(unsigned i=0;i<2;++i)if(enabled[i])NetworkGateway_Poll(&gateways[i],&queues[i],tick,gatewaySend,(void *)(uintptr_t)i);
}
static int sensorSend(const uint8_t *frame,uint16_t n,void *context) {
    (void)context;memcpy(request,frame,n);if(frame[2]==NETWORK_DISCOVER)++discoveries;
    for(unsigned i=0;i<2;++i)if(enabled[i])NetworkGateway_Handle(&gateways[i],&queues[i],&buses[i],frame,n,tick,gatewaySend,(void *)(uintptr_t)i);
    return 1;
}
static uint16_t receive(uint8_t *out,uint16_t capacity,void *context) {
    (void)context;if(!receivedCount)return 0;RadioFrame first=received[0];--receivedCount;
    memmove(received,received+1,receivedCount*sizeof(received[0]));rssi=first.rssi;
    if(first.length>capacity)return 0;
    memcpy(out,first.bytes,first.length);return first.length;
}
static int signalRssi(void *context){(void)context;return rssi;}
static const NetworkSensorIO io={clockTick,sensorSend,receive,signalRssi,service,NULL};
static int associate(NetworkSensor *sensor,unsigned id) {
    if(!NetworkSensor_Init(sensor,&buses[id+2],sensorUid[id],tick))return 0;
    int replay;for(unsigned n=0;n<10;++n){tick=sensor->actionDue;receivedCount=0;if(NetworkSensor_Ensure(sensor,&buses[id+2],"TEST1",&io,&replay))return replay;}
    return 0;
}
static uint16_t vibration(uint8_t out[252],uint32_t session,uint32_t sequence,uint16_t start) {
    CaptureV2Identity identity={0};memcpy(identity.key,"TEST1",6);identity.session=session;identity.sequence=sequence;
    int16_t xyz[38*3];for(unsigned i=0;i<38*3;++i)xyz[i]=(int16_t)(i-70);
    return CaptureV2_MakeV(out,252,&identity,4096,start,xyz);
}
static int exchange(NetworkSensor *sensor,const uint8_t *packet,uint16_t n,uint8_t reply[24],uint16_t *size) {
    memcpy(logical,packet,n);logicalLength=n;return NetworkSensor_Exchange(sensor,packet,n,&io,reply,size);
}
static unsigned owner(const NetworkSensor *sensor){return !memcmp(sensor->association.state.gateway,gatewayUid[1],12)?1U:0U;}
static void test_discovery_and_balancing(void) {
    reset();NetworkSensor sensors[3];
    CHECK(associate(&sensors[0],0));CHECK(owner(&sensors[0])==0);
    CHECK(associate(&sensors[1],1));CHECK(owner(&sensors[1])==1);
    CHECK(associate(&sensors[2],2));CHECK(owner(&sensors[2])==0);
    CHECK(NetworkGateway_Active(&gateways[0])==2&&NetworkGateway_Active(&gateways[1])==1);
    CHECK(queues[0].state.count==2&&queues[1].state.count==1);CHECK(discoveries==3);++test_count;
}
static void test_wrong_destination_has_no_effect(void) {
    reset();NetworkSensor sensor;CHECK(associate(&sensor,0));uint8_t packet[252],frame[252];uint16_t n=vibration(packet,5,1,0);
    uint16_t bytes=Network_Data(frame,252,gatewayUid[0],sensorUid[0],1,packet,n,0);
    unsigned before=writes[1],replyCount=sends[1];uint32_t count=queues[1].state.count;
    CHECK(!NetworkGateway_Handle(&gateways[1],&queues[1],&buses[1],frame,bytes,tick,gatewaySend,(void *)1));
    CHECK(writes[1]==before&&sends[1]==replyCount&&queues[1].state.count==count);
    CHECK(NetworkGateway_Active(&gateways[1])==0&&!gateways[1].partialLength);++test_count;
}
static void test_three_sensors_same_legacy_key(void) {
    reset();NetworkSensor sensors[3];for(unsigned i=0;i<3;++i)CHECK(associate(&sensors[i],i));
    uint8_t packet[252],reply[24];uint16_t size,n=vibration(packet,5,1,0);
    CHECK(exchange(&sensors[0],packet,n,reply,&size)==1&&reply[0]=='A');
    n=vibration(packet,5,1,38);CHECK(exchange(&sensors[2],packet,n,reply,&size)==1&&reply[0]=='R');
    n=vibration(packet,5,1,0);CHECK(exchange(&sensors[2],packet,n,reply,&size)==1&&reply[0]=='A');
    n=vibration(packet,5,1,38);CHECK(exchange(&sensors[2],packet,n,reply,&size)==1&&reply[0]=='A');
    CHECK(queues[0].state.count==8&&queues[1].state.count==1);++test_count;
}
static void test_partial_custody_and_timeout(void) {
    reset();NetworkSensor sensor;CHECK(associate(&sensor,0));uint8_t packet[252],reply[24];uint16_t size,n=vibration(packet,5,1,0);
    dropPartial=1;CHECK(!exchange(&sensor,packet,n,reply,&size));CHECK(queues[0].state.count==1&&partials==1&&custodies==0);
    tick+=NETWORK_PART_TIMEOUT_MS;service(NULL);CHECK(!gateways[0].partialLength);
    dropPartial=0;receivedCount=0;CHECK(exchange(&sensor,packet,n,reply,&size)==1&&reply[0]=='A');
    CHECK(queues[0].state.count==3&&custodies==1);++test_count;
}
static void test_lost_join_confirmation(void) {
    reset();NetworkSensor sensor;dropJoined=1;CHECK(associate(&sensor,0));
    CHECK(owner(&sensor)==0&&sensor.association.state.radioGeneration==1);
    CHECK(NetworkGateway_Active(&gateways[0])==1&&queues[0].state.count==1&&discoveries==1);++test_count;
}
static void test_failure_handover_same_capture(void) {
    reset();NetworkSensor sensor;CHECK(associate(&sensor,0));uint8_t packet[252],reply[24],identity[16];uint16_t size,n=vibration(packet,5,7,0);
    CHECK(exchange(&sensor,packet,n,reply,&size)==1);memcpy(identity,packet,16);enabled[0]=0;
    n=vibration(packet,5,7,38);for(unsigned i=0;i<3;++i)CHECK(!exchange(&sensor,packet,n,reply,&size));
    CHECK(!sensor.verified&&sensor.forceDiscovery);tick=sensor.actionDue;receivedCount=0;int replay;
    CHECK(NetworkSensor_Ensure(&sensor,&buses[2],"TEST1",&io,&replay)&&replay);
    CHECK(owner(&sensor)==1&&sensor.association.state.radioGeneration==2);
    n=vibration(packet,5,7,0);CHECK(!memcmp(identity,packet,16));CHECK(exchange(&sensor,packet,n,reply,&size)==1);
    CHECK(queues[1].state.count==3);++test_count;
}
static void test_gateway_reboot_requires_rejoin(void) {
    reset();NetworkSensor sensor;CHECK(associate(&sensor,0));uint8_t packet[252],reply[24];uint16_t size,n=vibration(packet,5,1,0);
    CHECK(exchange(&sensor,packet,n,reply,&size)==1);NetworkGateway_Init(&gateways[0],gatewayUid[0]);
    CHECK(FramQueue_Init(&queues[0],&buses[0])&&queues[0].state.count==3);
    n=vibration(packet,5,1,38);CHECK(!exchange(&sensor,packet,n,reply,&size)&&!sensor.verified);
    tick=sensor.actionDue;int replay;CHECK(NetworkSensor_Ensure(&sensor,&buses[2],"TEST1",&io,&replay));
    CHECK(sensor.association.state.radioGeneration==1&&owner(&sensor)==0);
    CHECK(exchange(&sensor,packet,n,reply,&size)==1&&reply[0]=='R');++test_count;
}
static void test_sensor_reboot_preserves_owner(void) {
    reset();NetworkSensor sensor,reboot;CHECK(associate(&sensor,0));
    CHECK(NetworkSensor_Init(&reboot,&buses[2],sensorUid[0],tick)&&!reboot.verified);
    tick=reboot.actionDue;int replay;CHECK(NetworkSensor_Ensure(&reboot,&buses[2],"TEST1",&io,&replay)&&replay);
    CHECK(owner(&reboot)==0&&reboot.association.state.radioGeneration==1&&queues[0].state.count==1);++test_count;
}
static void test_final_receipts_and_slow_4g(void) {
    reset();NetworkSensor sensor;CHECK(associate(&sensor,0));uint8_t packet[252],reply[24];uint16_t size;
    CHECK(CaptureV2_MakeS(packet,252,"TEST1",0));
    CHECK(exchange(&sensor,packet,16,reply,&size)==NETWORK_CUSTODY_PENDING&&sensor.verified&&sensor.failures==0);
    receivedCount=0;serverReply=1;CHECK(exchange(&sensor,packet,16,reply,&size)==1&&size==20&&reply[0]=='P');
    uint16_t n=vibration(packet,123,1,0);CHECK(exchange(&sensor,packet,n,reply,&size)==1);
    CaptureV2Summary summary={0};memcpy(summary.identity.key,"TEST1",6);summary.identity.session=123;summary.identity.sequence=1;
    summary.samples=4096;summary.sampleRate=3200;summary.sensitivity=4096;summary.rawCrc32=0x12345678;
    CHECK(CaptureV2_MakeD(packet,252,&summary));CHECK(exchange(&sensor,packet,36,reply,&size)==1&&size==24&&reply[0]=='C');
    CHECK(CaptureV2_CommitMatches(reply,size,&summary));++test_count;
}
static void test_old_reply_and_atomic_failure(void) {
    reset();NetworkSensor sensor;CHECK(associate(&sensor,0));uint8_t packet[252],ack[8],wrong[252],out[24];uint16_t size,n=vibration(packet,5,1,0);
    DeliveryFrame_Receipt(ack,packet,n,'A');uint8_t part[252];Network_Data(part,252,gatewayUid[1],sensorUid[0],1,packet,n,1);
    uint16_t bytes=Network_Reply(wrong,252,part,NETWORK_RECEIPT,ack,8);enqueue(wrong,bytes,-60);
    failAfter[0]=4;CHECK(!exchange(&sensor,packet,n,out,&size));CHECK(!custodies);
    failAfter[0]=-1;FramQueue reboot;CHECK(FramQueue_Init(&reboot,&buses[0])&&reboot.state.count==1);
    CHECK(sensor.verified&&sensor.failures==1);++test_count;
}
static void test_json_worst_case_and_alias(void) {
    reset();uint8_t packet[252],first[252],second[252],header[40];char json[1700],board[20];int16_t xyz[38*3];
    for(unsigned i=0;i<38*3;++i)xyz[i]=-32768;
    CaptureV2Identity identity={0};memcpy(identity.key,"TEST1",6);identity.session=identity.sequence=UINT32_MAX;
    uint16_t n=CaptureV2_MakeV(packet,252,&identity,4096,4028,xyz);CHECK(n==250);
    uint16_t a=Network_Data(first,252,gatewayUid[0],sensorUid[0],UINT32_MAX,packet,n,0);
    uint16_t b=Network_Data(second,252,gatewayUid[0],sensorUid[0],UINT32_MAX,packet,n,1);memcpy(header,second,40);
    CHECK(Network_Assemble(first,a,second,b,first)==n&&!memcmp(first,packet,n));
    CHECK(CaptureV2_Json(first,n,json,sizeof(json)));Network_CompactUid(board,gatewayUid[0]);
    CHECK(MainboardHealth_Envelope(json,sizeof(json),board)&&NetworkHttp_Metadata(json,sizeof(json),header));
    CHECK(strlen(json)<1700&&strstr(json,"4294967295")&&strstr(json,"sensorUid"));
    Transmission_VibrationPackage legacy={0};legacy.type='V';memcpy(legacy.key,"TEST1",6);legacy.acquisitionTag=7;legacy.start=4000;legacy.end=4040;
    for(unsigned i=0;i<40;++i)legacy.dataPackage[i].x=legacy.dataPackage[i].y=legacy.dataPackage[i].z=-32768;
    a=Network_Data(first,252,gatewayUid[0],sensorUid[0],UINT32_MAX,(const uint8_t *)&legacy,252,0);
    b=Network_Data(second,252,gatewayUid[0],sensorUid[0],UINT32_MAX,(const uint8_t *)&legacy,252,1);memcpy(header,second,40);
    CHECK(Network_Assemble(first,a,second,b,first)==252&&Delivery_Json(first,252,json,sizeof(json)));
    CHECK(MainboardHealth_Envelope(json,sizeof(json),board)&&NetworkHttp_Metadata(json,sizeof(json),header)&&strlen(json)<1700);
    n=Network_Control(first,252,NETWORK_JOIN,gatewayUid[0],sensorUid[0],UINT32_MAX,"TEST1",6);
    CHECK(NetworkHttp_Join(first,n,json,sizeof(json))&&strstr(json,"\"type\":\"G\""));
    CHECK(!NetworkHttp_Join(first,n,json,20));++test_count;
}
static void test_no_gateway_then_capacity_admission(void) {
    reset();enabled[0]=enabled[1]=0;NetworkSensor sensor;CHECK(NetworkSensor_Init(&sensor,&buses[2],sensorUid[0],tick));
    tick=sensor.actionDue;int replay;CHECK(!NetworkSensor_Ensure(&sensor,&buses[2],"TEST1",&io,&replay));
    CHECK(!sensor.verified&&sensor.association.state.radioGeneration==1);enabled[1]=1;
    tick=sensor.actionDue;CHECK(NetworkSensor_Ensure(&sensor,&buses[2],"TEST1",&io,&replay)&&owner(&sensor)==1);
    CHECK(sensor.association.state.radioGeneration==2);
    queues[1].state.count=FRAM_QUEUE_CAPACITY;uint8_t frame[252];uint16_t n=Network_Control(frame,252,NETWORK_JOIN,gatewayUid[1],sensorUid[1],1,"TEST1",6);
    receivedCount=0;CHECK(NetworkGateway_Handle(&gateways[1],&queues[1],&buses[1],frame,n,tick,gatewaySend,(void *)1));
    CHECK(receivedCount==1&&received[0].bytes[2]==NETWORK_BUSY&&NetworkGateway_Active(&gateways[1])==1);++test_count;
}
static void loadMembers(unsigned board,unsigned active) {
    for(unsigned i=1;i<active;++i) {
        NetworkMember *m=&gateways[board].members[i];memset(m,0,sizeof(*m));m->sensor[0]=(uint8_t)(100+i);
        m->generation=1;m->lastSeen=tick;
    }
}
static int survey(NetworkSensor *sensor,int pending) {
    tick=sensor->probeDue;receivedCount=0;return NetworkSensor_CheckBalance(sensor,&buses[2],&io,pending);
}
static void test_stable_healthy_redistribution_and_full_owner(void) {
    reset();NetworkSensor sensor;CHECK(associate(&sensor,0));loadMembers(0,NETWORK_MEMBER_LIMIT);
    unsigned before=writes[0]+writes[1]+writes[2];uint32_t generation=sensor.association.state.radioGeneration;
    CHECK(!survey(&sensor,0)&&sensor.balanceVotes==1&&sensor.verified&&owner(&sensor)==0);
    CHECK(writes[0]+writes[1]+writes[2]==before); // Status never queues a JOIN or modifies FRAM.
    CHECK(survey(&sensor,0)&&!sensor.verified&&owner(&sensor)==1);
    CHECK(sensor.association.state.radioGeneration==generation+1&&sensor.association.state.phase==NETWORK_SELECTED);
    CHECK(NetworkGateway_Active(&gateways[0])==NETWORK_MEMBER_LIMIT-1);
    NetworkAssociation reboot;CHECK(NetworkAssociation_Init(&reboot,&buses[2],sensorUid[0]));
    CHECK(!memcmp(reboot.state.gateway,gatewayUid[1],12)&&reboot.state.radioGeneration==generation+1);
    int replay;CHECK(NetworkSensor_Ensure(&sensor,&buses[2],"TEST1",&io,&replay)&&!replay);
    CHECK(NetworkGateway_Active(&gateways[1])==1&&discoveries==1);
    uint8_t packet[252],reply[24];uint16_t size,n=vibration(packet,5,7,0);
    before=writes[0];CHECK(exchange(&sensor,packet,n,reply,&size)==1&&reply[0]=='A');CHECK(writes[0]==before);
    CHECK(CaptureV2_U32(packet+8)==5&&CaptureV2_U32(packet+12)==7);++test_count;
}
static void test_balance_gates_transient_load_and_correlated_status(void) {
    reset();NetworkSensor sensor;CHECK(associate(&sensor,0));loadMembers(0,8);
    uint32_t now=tick;unsigned before=sends[0]+sends[1];
    CHECK(!NetworkSensor_CheckBalance(&sensor,&buses[2],&io,0)&&sends[0]+sends[1]==before);
    CHECK(!survey(&sensor,1)&&!sensor.balanceVotes&&sends[0]+sends[1]==before);
    CHECK(!survey(&sensor,0)&&sensor.balanceVotes==1);
    for(unsigned i=1;i<NETWORK_MEMBER_LIMIT;++i)memset(&gateways[0].members[i],0,sizeof(NetworkMember));
    CHECK(!survey(&sensor,0)&&!sensor.balanceVotes&&owner(&sensor)==0);
    loadMembers(0,8);CHECK(!survey(&sensor,0)&&sensor.balanceVotes==1);
    dropStatus[0]=1;CHECK(!survey(&sensor,0)&&!sensor.balanceVotes&&sensor.verified);
    dropStatus[0]=0;invalidStatusNonce=1;CHECK(!survey(&sensor,0)&&!sensor.balanceVotes);
    invalidStatusNonce=0;signals[1]=-140;CHECK(!survey(&sensor,0)&&!sensor.balanceVotes);
    CHECK(sensor.association.state.radioGeneration==1&&owner(&sensor)==0&&tick>now);++test_count;
}
static void test_balance_capacity_and_durable_generation_failure(void) {
    reset();NetworkSensor sensor;CHECK(associate(&sensor,0));loadMembers(0,8);loadMembers(1,NETWORK_MEMBER_LIMIT);
    // Slot zero on the other gateway is occupied by another physical sensor.
    gateways[1].members[0].sensor[0]=99;gateways[1].members[0].generation=1;gateways[1].members[0].lastSeen=tick;
    CHECK(!survey(&sensor,0)&&!sensor.balanceVotes&&owner(&sensor)==0);
    memset(gateways[1].members,0,sizeof(gateways[1].members));CHECK(!survey(&sensor,0)&&sensor.balanceVotes==1);
    failAfter[2]=0;CHECK(survey(&sensor,0)&&!sensor.verified&&!sensor.association.ready);
    CHECK(NetworkGateway_Member(&gateways[0],sensorUid[0])!=NULL&&queues[1].state.count==0);
    failAfter[2]=-1;NetworkSensor reboot;CHECK(NetworkSensor_Init(&reboot,&buses[2],sensorUid[0],tick));
    CHECK(owner(&reboot)==0&&reboot.association.state.radioGeneration==1);tick=reboot.actionDue;
    int replay;CHECK(NetworkSensor_Ensure(&reboot,&buses[2],"TEST1",&io,&replay)&&replay);++test_count;
}
void run_tests(void) {
    test_discovery_and_balancing();if(failure_line)goto done;
    test_wrong_destination_has_no_effect();if(failure_line)goto done;
    test_three_sensors_same_legacy_key();if(failure_line)goto done;
    test_partial_custody_and_timeout();if(failure_line)goto done;
    test_lost_join_confirmation();if(failure_line)goto done;
    test_failure_handover_same_capture();if(failure_line)goto done;
    test_gateway_reboot_requires_rejoin();if(failure_line)goto done;
    test_sensor_reboot_preserves_owner();if(failure_line)goto done;
    test_final_receipts_and_slow_4g();if(failure_line)goto done;
    test_old_reply_and_atomic_failure();if(failure_line)goto done;
    test_json_worst_case_and_alias();if(failure_line)goto done;
    test_no_gateway_then_capacity_admission();if(failure_line)goto done;
    test_stable_healthy_redistribution_and_full_owner();if(failure_line)goto done;
    test_balance_gates_transient_load_and_correlated_status();if(failure_line)goto done;
    test_balance_capacity_and_durable_generation_failure();
done:
    diagnostics[0]=queues[0].state.count;diagnostics[1]=queues[1].state.count;
    diagnostics[2]=discoveries;diagnostics[3]=tick;diagnostics[4]=partials;diagnostics[5]=custodies;
    diagnostics[6]=sends[0];diagnostics[7]=sends[1];finished=1;
}
