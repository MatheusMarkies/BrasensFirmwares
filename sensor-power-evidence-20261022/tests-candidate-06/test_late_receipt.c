/* Reuse the verified transport fixture; simulated RF delivery is not a bench test. */
#define run_tests original_transport_tests
#include "C:/Users/Matheus Markies/Documents/ChatGPT/Analise de Vibração/multi-mainboard-implementation/tests/test_network_runtime.c"
#undef run_tests
#include "SensorJournalV2.h"

static uint8_t delayed[68];
static uint16_t delayedLength;
static uint32_t finalDue;
static int responseMode,lateReceived;
static int delayedSend(const uint8_t *frame,uint16_t n,void *context){
    int result=sensorSend(frame,n,context);
    if(frame[2]==NETWORK_DATA && logicalLength==36 && logical[0]=='D'){
        CaptureV2Summary summary;uint8_t native[24];
        if(CaptureV2_ReadD(logical,logicalLength,&summary)){
            if(responseMode==2)summary.rawCrc32^=1U;
            CaptureV2_MakeC(native,sizeof(native),&summary.identity,summary.rawCrc32);
            delayedLength=Network_Reply(delayed,sizeof(delayed),frame,NETWORK_RECEIPT,native,24);
            finalDue=tick+(responseMode==0?6000U:100U);
        }
    }
    return result;
}
static uint16_t delayedReceive(uint8_t *out,uint16_t capacity,void *context){
    if(delayedLength && (int32_t)(tick-finalDue)>=0){enqueue(delayed,delayedLength,-70);delayedLength=0;++lateReceived;}
    return receive(out,capacity,context);
}
static const NetworkSensorIO delayedIO={clockTick,delayedSend,delayedReceive,signalRssi,service,NULL};
static int delayedExchange(NetworkSensor *sensor,const uint8_t *packet,uint16_t n,uint8_t reply[24],uint16_t *size){
    memcpy(logical,packet,n);logicalLength=n;
    return NetworkSensor_Exchange(sensor,packet,n,&delayedIO,reply,size);
}
static void test_lost_final_while_asleep(void){
    reset();NetworkSensor sensor;CHECK(associate(&sensor,0));
    uint8_t packet[252],reply[24],savedD[36];uint16_t size;
    SensorJournalV2 journal,reboot;CHECK(SensorV2_Init(&buses[2],&journal));
    CaptureV2_MakeP(reply,sizeof(reply),"TEST1",0,1);CHECK(SensorV2_Provision(&buses[2],&journal,"TEST1",reply,20));
    int16_t raw[38*3];for(unsigned i=0;i<38*3;++i)raw[i]=(int16_t)i;
    CHECK(FRAM_WriteVerified(&buses[2],0,raw,sizeof(raw))==HAL_OK);
    CaptureV2Summary summary={{"TEST1",1,1},3200,38,4096,0,0,CaptureV2_Crc32(raw,sizeof(raw)),0};
    CHECK(SensorV2_Begin(&buses[2],&journal,&summary));
    uint16_t n=SensorV2_ReadPacket(&buses[2],&journal,packet,sizeof(packet));
    CHECK(exchange(&sensor,packet,n,reply,&size)==1&&SensorV2_AcknowledgePacket(&buses[2],&journal));
    CHECK(SensorV2_ReadPacket(&buses[2],&journal,packet,sizeof(packet))==36);memcpy(savedD,packet,36);
    responseMode=0;delayedLength=lateReceived=0;uint32_t began=tick;
    CHECK(delayedExchange(&sensor,packet,36,reply,&size)==NETWORK_CUSTODY_PENDING);
    CHECK(!size && tick-began>=NETWORK_FINAL_WINDOW_MS && !lateReceived && journal.pending);
    CHECK(SensorV2_AcknowledgePacket(&buses[2],&journal) && journal.pending);
    CHECK(SensorV2_Init(&buses[2],&reboot) && reboot.pending);
    /* Radio Sleep discards C received after the 5 s window; no journal change. */
    tick=finalDue+200;delayedLength=0;receivedCount=0;
    CHECK(SensorV2_Init(&buses[2],&reboot)&&reboot.pending&&reboot.summary.rawCrc32==summary.rawCrc32);
    CHECK(SensorV2_ReadPacket(&buses[2],&reboot,packet,sizeof(packet))==36 && !memcmp(packet,savedD,36));
    responseMode=1;CHECK(delayedExchange(&sensor,packet,36,reply,&size)==1&&size==24&&lateReceived==1);
    CHECK(SensorV2_CommitRemote(&buses[2],&reboot,reply,size));
    CHECK(SensorV2_Init(&buses[2],&journal)&&!journal.pending&&journal.acquisitionSequence==1);++test_count;
}
static void test_wrong_final_crc_and_late_provision(void){
    reset();NetworkSensor sensor;CHECK(associate(&sensor,0));uint8_t packet[252],reply[24];uint16_t size;
    uint16_t n=vibration(packet,1,1,0);CHECK(exchange(&sensor,packet,n,reply,&size)==1);
    CaptureV2Summary summary={{"TEST1",1,1},3200,4096,4096,0,0,0x12345678,0};
    CHECK(CaptureV2_MakeD(packet,252,&summary));responseMode=2;delayedLength=lateReceived=0;
    CHECK(delayedExchange(&sensor,packet,36,reply,&size)==NETWORK_CUSTODY_PENDING && !size && lateReceived==1);
    responseMode=1;CHECK(delayedExchange(&sensor,packet,36,reply,&size)==1&&CaptureV2_CommitMatches(reply,size,&summary));
    SensorJournalV2 journal;CHECK(SensorV2_Init(&buses[2],&journal)&&SensorV2_NeedsSession(&journal));
    /* A custody ACK for S never provisions a session; retry obtains P. */
    CHECK(CaptureV2_MakeS(packet,252,"TEST1",0));serverReply=0;receivedCount=0;
    CHECK(exchange(&sensor,packet,16,reply,&size)==NETWORK_CUSTODY_PENDING&&!size&&SensorV2_NeedsSession(&journal));
    tick+=6000;receivedCount=0;serverReply=1;
    CHECK(exchange(&sensor,packet,16,reply,&size)==1&&reply[0]=='P');
    CHECK(SensorV2_Provision(&buses[2],&journal,"TEST1",reply,size));++test_count;
}
void run_tests(void){
    original_transport_tests();if(failure_line)return;finished=0;
    test_lost_final_while_asleep();if(failure_line)return;
    test_wrong_final_crc_and_late_provision();if(failure_line)return;finished=1;
}
