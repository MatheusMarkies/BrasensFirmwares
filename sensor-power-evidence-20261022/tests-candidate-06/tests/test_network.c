#include "FramQueue.h"
#include "NetworkAssociation.h"
#include <string.h>
static uint8_t memory[FRAM_MEMORY_SIZE],snapshot[FRAM_MEMORY_SIZE];
static I2C_HandleTypeDef bus;
static int failAfter=-1;
volatile unsigned test_count,failure_line,finished;
#define CHECK(x) do {if(!(x)){failure_line=__LINE__;return;}} while(0)
HAL_StatusTypeDef HAL_I2C_IsDeviceReady(I2C_HandleTypeDef *b,uint16_t d,uint32_t n,uint32_t t) {
    (void)b;(void)n;(void)t;return d==0xa0?HAL_OK:HAL_ERROR;
}
HAL_StatusTypeDef HAL_I2C_Mem_Write(I2C_HandleTypeDef *b,uint16_t dev,uint16_t word,uint16_t mode,uint8_t *data,uint16_t n,uint32_t timeout) {
    (void)b;(void)timeout;uint32_t address=((uint32_t)(dev&2U)<<15)|word;
    if((dev!=0xa0&&dev!=0xa2)||mode!=I2C_MEMADD_SIZE_16BIT||address+n>FRAM_MEMORY_SIZE||failAfter==0)return HAL_ERROR;
    if(failAfter>0)--failAfter;
    memcpy(memory+address,data,n);return HAL_OK;
}
HAL_StatusTypeDef HAL_I2C_Mem_Read(I2C_HandleTypeDef *b,uint16_t dev,uint16_t word,uint16_t mode,uint8_t *data,uint16_t n,uint32_t timeout) {
    (void)b;(void)timeout;uint32_t address=((uint32_t)(dev&2U)<<15)|word;
    if((dev!=0xa0&&dev!=0xa2)||mode!=I2C_MEMADD_SIZE_16BIT||address+n>FRAM_MEMORY_SIZE)return HAL_ERROR;
    memcpy(data,memory+address,n);return HAL_OK;
}
static const uint8_t sensor[12]={1,2,3,4,5,6,7,8,9,10,11,12};
static const uint8_t a[12]={0x14,0x47,0x38,0x30,0x39,0x36,0x31,0x33,0,0x2a,0,0x41};
static const uint8_t b[12]={0x24,0x47,0x38,0x30,0x39,0x36,0x31,0x33,0,0x2a,0,0x41};
static void reset(void){memset(memory,0xff,sizeof(memory));failAfter=-1;}
static Transmission_VibrationPackage capture(unsigned value) {
    Transmission_VibrationPackage p={0};p.type='V';memcpy(p.key,"TEST1",6);p.acquisitionTag=7;p.start=0;p.end=40;
    for(unsigned i=0;i<40;++i){p.dataPackage[i].x=(int16_t)(value+i);p.dataPackage[i].y=-5;p.dataPackage[i].z=50;}
    return p;
}
static void test_identity(void) {
    uint8_t uid[12];char key[25],compact[20];Network_Uid(uid,0x14473830,0x39363133,0x002a0041);
    CHECK(!memcmp(uid,a,12));Network_HexUid(key,uid);CHECK(!strcmp(key,"1447383039363133002a0041"));
    Network_CompactUid(compact,uid);CHECK(!strcmp(compact,"MB-FEc4MDk2MTMAKgBB"));
    CHECK(Network_Crc32("123456789",9)==0xcbf43926U);++test_count;
}
static void test_addressing_and_parts(void) {
    uint8_t first[252],second[252],out[252],wrongSensor[12];memcpy(wrongSensor,sensor,12);++wrongSensor[11];
    Transmission_VibrationPackage p=capture(1);
    uint16_t n=Network_Data(first,sizeof(first),a,sensor,9,(const uint8_t *)&p,sizeof(p),0);
    uint16_t m=Network_Data(second,sizeof(second),a,sensor,9,(const uint8_t *)&p,sizeof(p),1);
    CHECK(n==252&&m==88);CHECK(Network_Valid(first,n)&&Network_Valid(second,m));
    CHECK(Network_For(first,n,a,sensor,9));CHECK(!Network_For(first,n,b,sensor,9));
    CHECK(!Network_For(first,n,a,wrongSensor,9));CHECK(!Network_For(first,n,a,sensor,10));
    CHECK(Network_Assemble(first,n,second,m,out)==252&&!memcmp(out,&p,252));
    memcpy(out,first,n);CHECK(Network_Assemble(out,n,second,m,out)==252&&!memcmp(out,&p,252));
    CHECK(!Network_Assemble(first,n,NULL,0,out));CHECK(!Network_Assemble(second,m,first,n,out));
    first[44]^=1;CHECK(!Network_Valid(first,n));++test_count;
}
static void test_mixed_packets_and_replies(void) {
    uint8_t first[252],second[252],other[252],out[252],reply[252],ack[8];
    Transmission_VibrationPackage p=capture(1),q=capture(2);
    uint16_t n=Network_Data(first,252,a,sensor,3,(uint8_t *)&p,252,0),m=Network_Data(second,252,a,sensor,3,(uint8_t *)&p,252,1);
    uint16_t z=Network_Data(other,252,a,sensor,3,(uint8_t *)&q,252,1);CHECK(!Network_Assemble(first,n,other,z,out));
    z=Network_Data(other,252,b,sensor,3,(uint8_t *)&p,252,1);CHECK(!Network_Assemble(first,n,other,z,out));
    z=Network_Data(other,252,a,sensor,4,(uint8_t *)&p,252,1);CHECK(!Network_Assemble(first,n,other,z,out));
    z=Network_Reply(reply,252,first,NETWORK_PART_ACK,NULL,0);CHECK(z==44&&Network_Valid(reply,z));
    DeliveryFrame_Receipt(ack,(uint8_t *)&p,252,'A');z=Network_Reply(reply,252,second,NETWORK_RECEIPT,ack,8);
    CHECK(z==52&&Network_For(reply,z,a,sensor,3));CHECK(Network_SamePacket(first,reply));
    CHECK(Network_Assemble(first,n,second,m,out)==252);++test_count;
}
static void test_control_validation(void) {
    uint8_t frame[252],zero[12]={0};uint16_t n;
    n=Network_Control(frame,252,NETWORK_DISCOVER,zero,sensor,1,NULL,0);CHECK(n==44&&Network_Valid(frame,n));
    n=Network_Control(frame,252,NETWORK_DISCOVER,a,sensor,1,NULL,0);CHECK(!Network_Valid(frame,n));
    n=Network_Control(frame,252,NETWORK_JOIN,a,sensor,1,"TEST1",6);CHECK(n==50&&Network_Valid(frame,n));
    n=Network_Control(frame,252,NETWORK_JOIN,a,sensor,1,"TE ST",6);CHECK(!Network_Valid(frame,n));
    n=Network_Control(frame,252,NETWORK_JOIN,a,sensor,1,"TEST12",6);CHECK(!Network_Valid(frame,n));
    n=Network_Control(frame,252,NETWORK_JOINED,a,sensor,1,NULL,0);CHECK(Network_Valid(frame,n));
    CHECK(!Network_Control(frame,43,NETWORK_JOINED,a,sensor,1,NULL,0));CHECK(!Network_Valid(frame,1));
    CHECK(!FramQueue_FrameValid(frame,1));++test_count;
}
static void test_association_reboot_and_handover(void) {
    reset();NetworkAssociation association,reboot;uint8_t reply[252];
    memset(memory,0x5a,4096*6);CHECK(NetworkAssociation_Init(&association,&bus,sensor));
    CHECK(NetworkAssociation_Discover(&association,&bus)&&association.state.radioGeneration==1);
    CHECK(NetworkAssociation_Select(&association,&bus,a));CHECK(!NetworkAssociation_Select(&association,&bus,b));
    uint16_t n=Network_Control(reply,252,NETWORK_JOINED,b,sensor,1,NULL,0);CHECK(!NetworkAssociation_Confirm(&association,&bus,reply,n));
    n=Network_Control(reply,252,NETWORK_JOINED,a,sensor,1,NULL,0);CHECK(NetworkAssociation_Confirm(&association,&bus,reply,n));
    CHECK(NetworkAssociation_Init(&reboot,&bus,sensor)&&reboot.state.phase==NETWORK_ASSOCIATED&&reboot.state.radioGeneration==1);
    CHECK(!memcmp(reboot.state.gateway,a,12));CHECK(NetworkAssociation_Discover(&reboot,&bus));
    CHECK(reboot.state.radioGeneration==2&&NetworkAssociation_Select(&reboot,&bus,b));
    CHECK(!NetworkAssociation_Confirm(&reboot,&bus,reply,n));
    n=Network_Control(reply,252,NETWORK_JOINED,b,sensor,2,NULL,0);CHECK(NetworkAssociation_Confirm(&reboot,&bus,reply,n));
    for(unsigned i=0;i<4096*6;++i)CHECK(memory[i]==0x5a);
    for(unsigned i=FRAM_MEMORY_SIZE-1024;i<FRAM_MEMORY_SIZE;++i)CHECK(memory[i]==0xff);
    CHECK(NetworkAssociation_Init(&association,&bus,sensor)&&!memcmp(association.state.gateway,b,12));
    CHECK(!NetworkAssociation_Init(&association,&bus,a));++test_count;
}
static void test_association_power_failure_and_exhaustion(void) {
    reset();NetworkAssociation association,reboot;CHECK(NetworkAssociation_Init(&association,&bus,sensor));
    CHECK(NetworkAssociation_Discover(&association,&bus));memcpy(snapshot,memory,sizeof(memory));
    for(int cut=0;cut<4;++cut){
        memcpy(memory,snapshot,sizeof(memory));CHECK(NetworkAssociation_Init(&association,&bus,sensor));
        failAfter=cut;CHECK(!NetworkAssociation_Discover(&association,&bus)&&!association.ready);failAfter=-1;
        CHECK(NetworkAssociation_Init(&reboot,&bus,sensor)&&reboot.state.radioGeneration==1);
    }
    association=reboot;association.state.radioGeneration=UINT32_MAX;CHECK(NetworkAssociation_Save(&association,&bus));
    CHECK(!NetworkAssociation_Discover(&association,&bus)&&!association.ready);
    CHECK(NetworkAssociation_Init(&reboot,&bus,sensor)&&reboot.state.radioGeneration==UINT32_MAX);++test_count;
}
static void test_atomic_queue_and_retry(void) {
    reset();FramQueue queue,reboot;FramQueueRecord record;uint8_t first[252],second[252];Transmission_VibrationPackage p=capture(1);
    uint16_t n=Network_Data(first,252,a,sensor,1,(uint8_t *)&p,252,0),m=Network_Data(second,252,a,sensor,1,(uint8_t *)&p,252,1);
    CHECK(FramQueue_Init(&queue,&bus));CHECK(!FramQueue_Push(&queue,&bus,first,n));
    CHECK(FramQueue_PushNetwork(&queue,&bus,first,n,second,m)&&queue.state.count==2);
    CHECK(!FramQueue_Pop(&queue,&bus)&&queue.state.count==2);
    CHECK(FramQueue_Init(&reboot,&bus)&&reboot.state.count==2);
    CHECK(FramQueue_PeekAt(&reboot,&bus,0,&record)&&!memcmp(record.bytes,first,n));
    CHECK(FramQueue_PeekAt(&reboot,&bus,1,&record)&&!memcmp(record.bytes,second,m));
    memory[FramQueue_Address(reboot.state.readIndex)+50]^=1;CHECK(!FramQueue_Peek(&reboot,&bus,&record));
    CHECK(FramQueue_PushNetwork(&reboot,&bus,first,n,second,m)&&reboot.state.count==2);
    CHECK(FramQueue_Peek(&reboot,&bus,&record));CHECK(FramQueue_RemoveMany(&reboot,&bus,2,1));
    CHECK(FramQueue_PushNetwork(&reboot,&bus,first,n,second,m)&&reboot.state.count==0);
    CHECK(FramQueue_Init(&queue,&bus)&&queue.state.count==0);++test_count;
}
static void test_queue_partial_writes(void) {
    reset();FramQueue queue,reboot;FramQueueRecord record;uint8_t first[252],second[252];Transmission_VibrationPackage p=capture(1);
    uint16_t n=Network_Data(first,252,a,sensor,1,(uint8_t *)&p,252,0),m=Network_Data(second,252,a,sensor,1,(uint8_t *)&p,252,1);
    CHECK(FramQueue_Init(&queue,&bus));memcpy(snapshot,memory,sizeof(memory));
    for(int cut=0;cut<12;++cut){
        memcpy(memory,snapshot,sizeof(memory));CHECK(FramQueue_Init(&queue,&bus));failAfter=cut;
        CHECK(!FramQueue_PushNetwork(&queue,&bus,first,n,second,m));failAfter=-1;
        CHECK(FramQueue_Init(&reboot,&bus)&&reboot.state.count==0);
    }
    CHECK(FramQueue_PushNetwork(&reboot,&bus,first,n,second,m));memcpy(snapshot,memory,sizeof(memory));
    for(int cut=0;cut<4;++cut){
        memcpy(memory,snapshot,sizeof(memory));CHECK(FramQueue_Init(&queue,&bus));failAfter=cut;
        CHECK(!FramQueue_RemoveMany(&queue,&bus,2,1)&&!queue.ready);failAfter=-1;
        CHECK(FramQueue_Init(&reboot,&bus)&&reboot.state.count==2&&FramQueue_Peek(&reboot,&bus,&record));
    }
    CHECK(FramQueue_RemoveMany(&reboot,&bus,2,0));
    CHECK(FramQueue_PushNetwork(&reboot,&bus,first,n,second,m)&&reboot.state.count==2);++test_count;
}
static void test_wraparound_and_control_queue(void) {
    reset();FramQueue queue,reboot;FramQueueRecord record;uint8_t first[252],second[252],frame[252];Transmission_VibrationPackage p=capture(1);
    uint16_t n=Network_Data(first,252,a,sensor,1,(uint8_t *)&p,252,0),m=Network_Data(second,252,a,sensor,1,(uint8_t *)&p,252,1);
    CHECK(FramQueue_Init(&queue,&bus));queue.state.readIndex=queue.state.writeIndex=FRAM_QUEUE_CAPACITY-1;
    CHECK(FramQueue_Commit(&queue,&bus));CHECK(FramQueue_PushNetwork(&queue,&bus,first,n,second,m));
    CHECK(FramQueue_Init(&reboot,&bus)&&reboot.state.writeIndex==1&&reboot.state.count==2);
    CHECK(FramQueue_PeekAt(&reboot,&bus,1,&record)&&!memcmp(record.bytes,second,m));CHECK(FramQueue_RemoveMany(&reboot,&bus,2,0));
    n=Network_Control(frame,252,NETWORK_JOIN,a,sensor,1,"TEST1",6);CHECK(FramQueue_Push(&reboot,&bus,frame,n));
    CHECK(FramQueue_Peek(&reboot,&bus,&record)&&record.bytes[2]==NETWORK_JOIN);
    n=Network_Control(frame,252,NETWORK_JOINED,a,sensor,1,NULL,0);CHECK(!FramQueue_Push(&reboot,&bus,frame,n));
    uint8_t legacy[252];CHECK(CaptureV2_MakeS(legacy,sizeof(legacy),"TEST1",0));
    n=Network_Data(frame,252,a,sensor,1,legacy,16,0);CHECK(FramQueue_PushNetwork(&reboot,&bus,frame,n,NULL,0));
    CHECK(reboot.state.count==2);++test_count;
}
void run_tests(void) {
    test_identity();if(failure_line)goto done;
    test_addressing_and_parts();if(failure_line)goto done;
    test_mixed_packets_and_replies();if(failure_line)goto done;
    test_control_validation();if(failure_line)goto done;
    test_association_reboot_and_handover();if(failure_line)goto done;
    test_association_power_failure_and_exhaustion();if(failure_line)goto done;
    test_atomic_queue_and_retry();if(failure_line)goto done;
    test_queue_partial_writes();if(failure_line)goto done;
    test_wraparound_and_control_queue();
done:finished=1;
}
