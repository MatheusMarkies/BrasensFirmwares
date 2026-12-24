#include "FramQueue.h"
#include "SensorJournal.h"
#include "SensorJournalV2.h"
#include "HttpDelivery.h"
#include "HttpDeliveryV2.h"
#include "ServerReplyV2.h"
#include <string.h>
static uint8_t memory[FRAM_MEMORY_SIZE], snapshot[FRAM_MEMORY_SIZE];
static I2C_HandleTypeDef bus;
static int failAfter=-1, corruptWrite=0, readFails=0;
static unsigned writes, reads, upperAccess;
volatile unsigned test_count, failure_line, finished;
#define CHECK(x) do { if (!(x)) { failure_line=__LINE__; return; } } while (0)
HAL_StatusTypeDef HAL_I2C_IsDeviceReady(I2C_HandleTypeDef *b, uint16_t d, uint32_t n, uint32_t t) { (void)b;(void)n;(void)t;return d==0xA0?HAL_OK:HAL_ERROR; }
static uint32_t address(uint16_t dev, uint16_t word) {
    if(dev!=0xA0 && dev!=0xA2) return FRAM_MEMORY_SIZE;
    if(dev==0xA2) ++upperAccess;
    return ((uint32_t)(dev & 2U)<<15) | word;
}
HAL_StatusTypeDef HAL_I2C_Mem_Write(I2C_HandleTypeDef *b,uint16_t dev,uint16_t word,uint16_t mode,uint8_t *data,uint16_t n,uint32_t timeout) {
    (void)b;(void)timeout;
    uint32_t a=address(dev,word);
    if(mode!=I2C_MEMADD_SIZE_16BIT || a+n>FRAM_MEMORY_SIZE) return HAL_ERROR;
    if(failAfter==0) return HAL_ERROR;
    if(failAfter>0) --failAfter;
    ++writes;memcpy(memory+a,data,n);
    if(corruptWrite && n) memory[a]^=0x80;
    return HAL_OK;
}
HAL_StatusTypeDef HAL_I2C_Mem_Read(I2C_HandleTypeDef *b,uint16_t dev,uint16_t word,uint16_t mode,uint8_t *data,uint16_t n,uint32_t timeout) {
    (void)b;(void)timeout;uint32_t a=address(dev,word);
    if(readFails || mode!=I2C_MEMADD_SIZE_16BIT || a+n>FRAM_MEMORY_SIZE) return HAL_ERROR;
    ++reads;memcpy(data,memory+a,n);return HAL_OK;
}
static void reset(void) { memset(memory,0xff,sizeof(memory));failAfter=-1;corruptWrite=readFails=0;writes=reads=upperAccess=0; }
static Transmission_VibrationPackage packet(unsigned id) {
    Transmission_VibrationPackage p={0};p.type='V';memcpy(p.key,"1111A",6);
    p.acquisitionTag=id%255+1;p.start=(id%SENSOR_PACKET_COUNT)*40;
    p.end=p.start+40;if(p.end>SAMPLES)p.end=SAMPLES;
    for(unsigned i=0;i<(unsigned)(p.end-p.start);i++){p.dataPackage[i].x=(int16_t)id;p.dataPackage[i].y=-1050;p.dataPackage[i].z=4000;}
    return p;
}
static Transmission_Data summary(void) {
    Transmission_Data d={0};d.type='D';memcpy(d.key,"1111A",6);d.acquisitionTag=7;d.total_samples=SAMPLES;d.sample_rate=3200;d.sensitivity=4096;return d;
}
static void test_fram(void) {
    reset();uint8_t data[600],out[600];for(unsigned i=0;i<600;i++)data[i]=(uint8_t)i;
    CHECK(FRAM_Init(&bus)==HAL_OK);
    CHECK(FRAM_WriteVerified(&bus,65530,data,sizeof(data))==HAL_OK);
    CHECK(FRAM_ReadData(&bus,65530,out,sizeof(out))==HAL_OK && !memcmp(data,out,600));
    CHECK(upperAccess>0 && memory[0]==0xff);
    CHECK(FRAM_WriteVerified(&bus,FRAM_MEMORY_SIZE-12,data,12)==HAL_OK);
    unsigned before=writes;
    CHECK(FRAM_WriteData(&bus,NULL,FRAM_MEMORY_SIZE-12,data,13)==HAL_ERROR && writes==before);
    CHECK(FRAM_ReadData(&bus,0xffffffff,out,1)==HAL_ERROR);
    CHECK(FRAM_WriteData(&bus,NULL,0,NULL,1)==HAL_ERROR);
    corruptWrite=1;CHECK(FRAM_WriteVerified(&bus,200,data,40)==HAL_ERROR);corruptWrite=0;
    readFails=1;CHECK(FRAM_ReadData(&bus,0,out,1)==HAL_ERROR);readFails=0;
    CHECK(FRAM_Crc32("123456789",9)==0xcbf43926U);
    ++test_count;
}
static void test_queue(void) {
    reset();FramQueue q,reboot;FramQueueRecord record;
    CHECK(FramQueue_Init(&q,&bus));
    Transmission_VibrationPackage p=packet(0);
    failAfter=0;CHECK(!FramQueue_Push(&q,&bus,&p,sizeof(p)) && q.state.count==0);failAfter=-1;
    CHECK(FramQueue_Push(&q,&bus,&p,sizeof(p)) && q.state.count==1);
    CHECK(FramQueue_Push(&q,&bus,&p,sizeof(p)) && q.state.count==1);
    CHECK(FramQueue_Init(&reboot,&bus) && reboot.state.count==1);
    CHECK(FramQueue_Peek(&reboot,&bus,&record) && !memcmp(&p,record.bytes,sizeof(p)));
    CHECK(FramQueue_Pop(&reboot,&bus));
    CHECK(FramQueue_Init(&q,&bus) && q.state.count==0);
    CHECK(FramQueue_Push(&q,&bus,&p,sizeof(p)) && q.state.count==0); /* ACK lost after upload */
    reset();CHECK(FramQueue_Init(&q,&bus));
    for(unsigned i=0;i<FRAM_QUEUE_CAPACITY;i++){p=packet(i);CHECK(FramQueue_Push(&q,&bus,&p,sizeof(p)));}
    CHECK(q.state.count==FRAM_QUEUE_CAPACITY && upperAccess>0);
    p=packet(900);CHECK(!FramQueue_Push(&q,&bus,&p,sizeof(p)));
    CHECK(FramQueue_Init(&reboot,&bus) && reboot.state.count==FRAM_QUEUE_CAPACITY);
    for(unsigned i=0;i<50;i++){
        p=packet(i);CHECK(FramQueue_Peek(&q,&bus,&record) && !memcmp(record.bytes,&p,sizeof(p)));
        CHECK(FramQueue_Pop(&q,&bus));p=packet(FRAM_QUEUE_CAPACITY+i);CHECK(FramQueue_Push(&q,&bus,&p,sizeof(p)));
    }
    for(unsigned i=50;i<FRAM_QUEUE_CAPACITY+50;i++){
        p=packet(i);CHECK(FramQueue_Peek(&q,&bus,&record) && !memcmp(record.bytes,&p,sizeof(p)));CHECK(FramQueue_Pop(&q,&bus));
    }
    CHECK(q.state.count==0);++test_count;
}
static void test_power_failure(void) {
    reset();FramQueue q,reboot;Transmission_VibrationPackage a=packet(0),b=packet(1);
    CHECK(FramQueue_Init(&q,&bus) && FramQueue_Push(&q,&bus,&a,sizeof(a)));
    memcpy(snapshot,memory,sizeof(memory));
    for(int cut=0;cut<8;cut++){
        memcpy(memory,snapshot,sizeof(memory));failAfter=-1;CHECK(FramQueue_Init(&q,&bus));
        failAfter=cut;CHECK(!FramQueue_Push(&q,&bus,&b,sizeof(b)));failAfter=-1;
        CHECK(FramQueue_Init(&reboot,&bus) && reboot.state.count==1);
        FramQueueRecord record;CHECK(FramQueue_Peek(&reboot,&bus,&record) && !memcmp(record.bytes,&a,sizeof(a)));
    }
    memcpy(memory,snapshot,sizeof(memory));CHECK(FramQueue_Init(&q,&bus));
    /* Torn dequeue journal leaves the old head available after restart. */
    failAfter=1;CHECK(!FramQueue_Pop(&q,&bus));failAfter=-1;
    CHECK(FramQueue_Init(&reboot,&bus) && reboot.state.count==1);
    /* Damaged payload is retained, never offered for HTTP. */
    memory[FramQueue_Address(reboot.state.readIndex)+20]^=1;
    FramQueueRecord record;CHECK(!FramQueue_Peek(&reboot,&bus,&record));
    /* A recognized damaged journal is not formatted automatically. */
    memory[sizeof(FramQueueState)-1]^=1;memory[2*sizeof(FramQueueState)-1]^=1;
    CHECK(!FramQueue_Init(&q,&bus));++test_count;
}
static void test_protocol_and_json(void) {
    Transmission_VibrationPackage p=packet(102),other=packet(103);
    CHECK(Delivery_Valid(&p,sizeof(p)));
    uint8_t ack[DELIVERY_ACK_SIZE];Delivery_MakeAck(ack,&p,sizeof(p));
    CHECK(Delivery_AckMatches(ack,sizeof(ack),&p,sizeof(p)));
    CHECK(!Delivery_AckMatches(ack,sizeof(ack),&other,sizeof(other)));
    CHECK(!Delivery_AckMatches((uint8_t*)"A",1,&p,sizeof(p)));
    Delivery_MakeReplay(ack,&p,sizeof(p));
    CHECK(Delivery_ReplayMatches(ack,sizeof(ack),&p,sizeof(p)));
    CHECK(!Delivery_AckMatches(ack,sizeof(ack),&p,sizeof(p)));
    CHECK(!Delivery_ReplayMatches(ack,sizeof(ack),&other,sizeof(other)));
    CHECK(!Delivery_ReplayMatches(ack,sizeof(ack)-1,&p,sizeof(p)));
    char json[1700];CHECK(Delivery_Json(&p,sizeof(p),json,sizeof(json)));
    CHECK(strstr(json,"\"start\":4080,\"end\":4096") && !strstr(json,",]}"));
    unsigned samples=0;for(char *c=json;(c=strstr(c,"\"x\""))!=NULL;c+=3)++samples;
    CHECK(samples==16);
    struct { char small[24];char guard[4]; } small;memcpy(small.guard,"ABCD",4);
    CHECK(!Delivery_Json(&p,sizeof(p),small.small,sizeof(small.small)) && !memcmp(small.guard,"ABCD",4));
    p.key[5]='Z';CHECK(!Delivery_Valid(&p,sizeof(p)));p=packet(0);p.start=65003;CHECK(!Delivery_Valid(&p,sizeof(p)));
    Transmission_Data d=summary();CHECK(Delivery_Json(&d,sizeof(d),json,sizeof(json)));
    CHECK(strstr(json,"\"rms_accel\"") && strstr(json,"\"sample_rate\":3200"));
    CHECK(Delivery_HttpStatus("OK\r\n")==0);
    CHECK(Delivery_HttpStatus("OK\r\n+HTTPACTION: 1,200,0")==0);
    CHECK(Delivery_HttpStatus("OK\r\n+HTTPACTION: 1,200,0\r\n")==200);
    CHECK(Delivery_HttpStatus("+HTTPACTION: 1,400,28\r\n")==400);
    CHECK(Delivery_HttpStatus("+HTTPACTION: 1,406,100\r\n")==406);
    CHECK(Delivery_HttpStatus("+HTTPACTION: 0,200,0\r\n")==0);
    CHECK(Delivery_HttpCommitted(200) && Delivery_HttpCommitted(201) && !Delivery_HttpCommitted(202) && !Delivery_HttpCommitted(400) && !Delivery_HttpCommitted(406) && !Delivery_HttpCommitted(706));
    ++test_count;
}
static void test_sensor_resume(void) {
    reset();SensorJournal s,reboot;CHECK(SensorJournal_Init(&bus,&s));
    s.summary=summary();s.pending=1;s.nextPacket=102;s.acquisitionSequence=6;
    VibrationRaw raw[16];for(unsigned i=0;i<16;i++){raw[i].x=i;raw[i].y=-200;raw[i].z=4096;}
    uint32_t crc=FRAM_Crc32(raw,sizeof(raw));
    CHECK(FRAM_WriteVerified(&bus,4080*sizeof(VibrationRaw),raw,sizeof(raw))==HAL_OK);
    CHECK(FRAM_WriteVerified(&bus,SENSOR_CRC_BASE+102*4,&crc,4)==HAL_OK);
    CHECK(SensorJournal_Save(&bus,&s) && SensorJournal_Init(&bus,&reboot));
    Transmission_VibrationPackage p;CHECK(SensorJournal_ReadPacket(&bus,&reboot,&p));
    CHECK(p.start==4080 && p.end==4096 && p.dataPackage[16].x==0);
    CHECK(SensorJournal_Acknowledge(&bus,&reboot));
    CHECK(SensorJournal_Init(&bus,&s) && s.pending && s.nextPacket==103);
    CHECK(SensorJournal_Acknowledge(&bus,&s));
    CHECK(SensorJournal_Init(&bus,&reboot) && !reboot.pending && reboot.nextPacket==104);
    ++test_count;
}
static void test_gateway_boot_reset(void) {
    reset();FramQueue q,reboot;Transmission_VibrationPackage p;
    CHECK(FramQueue_Init(&q,&bus));
    for(unsigned i=0;i<FRAM_QUEUE_CAPACITY;i++) { p=packet(i);CHECK(FramQueue_Push(&q,&bus,&p,sizeof(p))); }
    memcpy(snapshot,memory,sizeof(memory));
    CHECK(FramQueue_Reset(&q,&bus) && q.ready && q.state.count==0);
    CHECK(FramQueue_Init(&reboot,&bus) && reboot.state.count==0);
    p=packet(509);CHECK(FramQueue_Push(&q,&bus,&p,sizeof(p)) && q.state.count==1);
    CHECK(FramQueue_Reset(&q,&bus) && q.state.count==0);
    CHECK(FramQueue_Push(&q,&bus,&p,sizeof(p)) && q.state.count==1); /* Duplicate history cleared. */
    for(int cut=0;cut<8;cut++) {
        memcpy(memory,snapshot,sizeof(memory));failAfter=cut;
        CHECK(!FramQueue_Reset(&q,&bus) && !q.ready);
        failAfter=-1;CHECK(FramQueue_Reset(&q,&bus) && q.ready && q.state.count==0);
        CHECK(FramQueue_Init(&reboot,&bus) && reboot.state.count==0);
    }
    memset(memory,0x5a,512);CHECK(FramQueue_Reset(&q,&bus) && q.state.count==0);
    ++test_count;
}
static void test_sensor_replay(void) {
    reset();SensorJournal s,reboot;CHECK(SensorJournal_Init(&bus,&s));
    s.summary=summary();s.pending=1;s.nextPacket=103;s.acquisitionSequence=6;
    VibrationRaw raw[40];for(unsigned i=0;i<40;i++){raw[i].x=i;raw[i].y=-200;raw[i].z=4096;}
    uint32_t crc=FRAM_Crc32(raw,sizeof(raw));
    CHECK(FRAM_WriteVerified(&bus,0,raw,sizeof(raw))==HAL_OK);
    CHECK(FRAM_WriteVerified(&bus,SENSOR_CRC_BASE,&crc,sizeof(crc))==HAL_OK);
    CHECK(SensorJournal_Save(&bus,&s));
    CHECK(SensorJournal_Replay(&bus,&s));
    CHECK(SensorJournal_Init(&bus,&reboot) && reboot.pending && reboot.nextPacket==0);
    CHECK(reboot.acquisitionSequence==6 && !memcmp(&s.summary,&reboot.summary,sizeof(s.summary)));
    Transmission_VibrationPackage p;CHECK(SensorJournal_ReadPacket(&bus,&reboot,&p));
    CHECK(p.start==0 && p.end==40 && !memcmp(p.dataPackage,raw,sizeof(raw)));
    failAfter=0;CHECK(!SensorJournal_Replay(&bus,&s));failAfter=-1;
    CHECK(SensorJournal_Init(&bus,&reboot) && reboot.pending && reboot.nextPacket==0);
    s.pending=0;CHECK(!SensorJournal_Replay(&bus,&s));
    ++test_count;
}
static void test_gateway_v2_json(void) {
    uint8_t frame[250];char json[1800];CaptureV2Identity id={"TEST1",0x12345678UL,0xF1234567UL};
    CaptureV2Summary summaryV2={id,3200,4096,4096,0,0,0xFFFFFFFFUL,0};
    CHECK(CaptureV2_MakeD(frame,sizeof(frame),&summaryV2));
    CHECK(CaptureV2_Json(frame,36,json,sizeof(json)));
    CHECK(strstr(json,"\"captureSession\":\"12345678\"") && strstr(json,"\"captureSequence\":4045620583"));
    CHECK(strstr(json,"\"temperature\":null") && strstr(json,"\"battery\":null") && !strstr(json,"batterySource"));
    CHECK(!strstr(json,"rms_accel") && strstr(json,"\"rawCrc32\":4294967295"));
    summaryV2.flags=3;summaryV2.temperature=-5;summaryV2.battery=0;
    CHECK(CaptureV2_MakeD(frame,sizeof(frame),&summaryV2));CHECK(CaptureV2_Json(frame,36,json,sizeof(json)));
    CHECK(strstr(json,"\"temperature\":-5") && strstr(json,"\"battery\":0,\"batterySource\":\"max17048\""));
    CHECK(!CaptureV2_Json(frame,36,json,20));
    int16_t raw[38*3];for(unsigned i=0;i<38*3;++i)raw[i]=INT16_MIN;
    CHECK(CaptureV2_MakeV(frame,sizeof(frame),&id,4096,0,raw)==250);
    CHECK(CaptureV2_Json(frame,250,json,sizeof(json)) && strlen(json)<1800);
    CHECK(strstr(json,"\"x\":-32768,\"y\":-32768,\"z\":-32768") && strstr(json,"\"end\":38"));
    CHECK(CaptureV2_MakeS(frame,sizeof(frame),"TEST1",1));CHECK(CaptureV2_Json(frame,16,json,sizeof(json)));
    CHECK(strstr(json,"\"previousSession\":\"00000001\""));
    ++test_count;
}
static void test_sensor_v2_commit(void) {
    reset();SensorJournalV2 s,reboot;uint8_t frame[250],reply[24];
    CHECK(SensorV2_Init(&bus,&s) && SensorV2_NeedsSession(&s));
    CHECK(CaptureV2_MakeP(reply,sizeof(reply),"TEST1",0,1));
    CHECK(!SensorV2_Provision(&bus,&s,"OTHER",reply,20));
    CHECK(SensorV2_Provision(&bus,&s,"TEST1",reply,20));
    CHECK(SensorV2_Init(&bus,&reboot) && reboot.session==1 && !SensorV2_NeedsSession(&reboot));
    int16_t raw[39*3];for(unsigned i=0;i<39*3;++i)raw[i]=(int16_t)((int)i-58);
    CHECK(FRAM_WriteVerified(&bus,0,raw,sizeof(raw))==HAL_OK);
    CaptureV2Summary summaryV2={{"TEST1",1,1},3200,39,4096,0,0,CaptureV2_Crc32(raw,sizeof(raw)),0};
    summaryV2.rawCrc32++;CHECK(!SensorV2_Begin(&bus,&s,&summaryV2) && !s.pending);summaryV2.rawCrc32--;
    CHECK(SensorV2_Begin(&bus,&s,&summaryV2) && s.pending && s.acquisitionSequence==1);
    CHECK(!SensorV2_Begin(&bus,&s,&summaryV2));
    CHECK(SensorV2_ReadPacket(&bus,&s,frame,sizeof(frame))==250);
    CHECK(!memcmp(frame+22,raw,38*6));CHECK(SensorV2_AcknowledgePacket(&bus,&s));
    CHECK(SensorV2_ReadPacket(&bus,&s,frame,sizeof(frame))==28 && CaptureV2_U16(frame+18)==38);
    CHECK(!memcmp(frame+22,raw+38*3,6));CHECK(SensorV2_AcknowledgePacket(&bus,&s));
    CHECK(SensorV2_ReadPacket(&bus,&s,frame,sizeof(frame))==36 && frame[0]=='D');
    CHECK(SensorV2_AcknowledgePacket(&bus,&s) && s.pending && s.nextPacket==2);
    CHECK(SensorV2_Init(&bus,&reboot) && reboot.pending && reboot.nextPacket==2);
    CaptureV2Identity wrong=summaryV2.identity;wrong.sequence++;
    CHECK(CaptureV2_MakeC(reply,sizeof(reply),&wrong,summaryV2.rawCrc32));
    CHECK(!SensorV2_CommitRemote(&bus,&s,reply,24) && s.pending);
    CHECK(CaptureV2_MakeC(reply,sizeof(reply),&summaryV2.identity,summaryV2.rawCrc32));
    failAfter=0;CHECK(!SensorV2_CommitRemote(&bus,&s,reply,24));failAfter=-1;
    CHECK(SensorV2_Init(&bus,&s) && s.pending); /* Caller stops on uncertain journal writes. */
    CHECK(SensorV2_Replay(&bus,&s) && s.pending && s.nextPacket==0);
    memory[0]^=1;CHECK(!SensorV2_ReadPacket(&bus,&s,frame,sizeof(frame)));memory[0]^=1;
    CHECK(SensorV2_CommitRemote(&bus,&s,reply,24));
    CHECK(SensorV2_Init(&bus,&s) && !s.pending && s.acquisitionSequence==1);
    s.acquisitionSequence=UINT32_MAX;CHECK(SensorV2_NeedsSession(&s));
    CHECK(CaptureV2_MakeP(reply,sizeof(reply),"TEST1",1,2));
    CHECK(SensorV2_Provision(&bus,&s,"TEST1",reply,20) && s.session==2 && s.acquisitionSequence==0);
    ++test_count;
}
static void test_v2_queue_and_receipts(void) {
    reset();FramQueue q,reboot;FramQueueRecord record;uint8_t frame[250],reply[24];
    CaptureV2Identity id={"TEST1",1,7};int16_t raw[38*3]={0};
    CHECK(FramQueue_Init(&q,&bus));
    CHECK(CaptureV2_MakeV(frame,sizeof(frame),&id,39,0,raw)==250);
    CHECK(FramQueue_Push(&q,&bus,frame,250)&&FramQueue_Peek(&q,&bus,&record));
    CHECK(FramQueue_Pop(&q,&bus));CHECK(FramQueue_Push(&q,&bus,frame,250)&&!q.state.count);
    CHECK(CaptureV2_MakeV(frame,sizeof(frame),&id,39,38,raw)==28);
    CHECK(FramQueue_Push(&q,&bus,frame,28)&&FramQueue_Peek(&q,&bus,&record));
    CHECK(DeliveryFrame_Length(record.bytes,252)==28&&FramQueue_Pop(&q,&bus));
    CaptureV2Summary summaryV2={id,3200,39,4096,0,0,0xFFFFFFFFUL,0};
    CHECK(CaptureV2_MakeD(frame,sizeof(frame),&summaryV2));
    CHECK(FramQueue_Push(&q,&bus,frame,36)&&FramQueue_Remove(&q,&bus,0));
    CHECK(FramQueue_Init(&reboot,&bus)&&FramQueue_Push(&reboot,&bus,frame,36)&&reboot.state.count==1);
    const char *commit="{\"status\":\"committed\",\"protocolVersion\":2,\"captureSession\":\"00000001\",\"captureSequence\":7,\"rawCrc32\":4294967295,\"captureId\":\"12345678-1234-1234-1234-123456789abc\",\"timestamp\":\"2026-10-08T21:40:00Z\",\"expiresAt\":\"2027-01-06T21:40:00.123456789Z\"}";
    CHECK(ServerReplyV2_Make(frame,36,commit,strlen(commit),reply,sizeof(reply))==24);
    CHECK(CaptureV2_CommitMatches(reply,24,&summaryV2));
    summaryV2.identity.sequence=8;CHECK(CaptureV2_MakeD(frame,sizeof(frame),&summaryV2));
    CHECK(!ServerReplyV2_Make(frame,36,commit,strlen(commit),reply,sizeof(reply)));
    summaryV2.identity.sequence=7;summaryV2.rawCrc32--;CHECK(CaptureV2_MakeD(frame,sizeof(frame),&summaryV2));
    CHECK(!ServerReplyV2_Make(frame,36,commit,strlen(commit),reply,sizeof(reply)));
    summaryV2.rawCrc32++;CHECK(CaptureV2_MakeD(frame,sizeof(frame),&summaryV2));
    CHECK(!ServerReplyV2_Make(frame,36,commit,strlen(commit)-1,reply,sizeof(reply)));
    char bad[401];snprintf(bad,sizeof(bad),"%.*s,\"status\":\"committed\"}",(int)strlen(commit)-1,commit);
    CHECK(!ServerReplyV2_Make(frame,36,bad,strlen(bad),reply,sizeof(reply)));
    const char *body;size_t bytes;char envelope[500];
    snprintf(envelope,sizeof(envelope),"OK\r\n\r\n+HTTPREAD: %u\r\n%s\r\n+HTTPREAD: 0\r\n\r\nOK\r\n",(unsigned)strlen(commit),commit);
    CHECK(ServerReplyV2_HttpBody(envelope,strlen(envelope),&body,&bytes)&&bytes==strlen(commit)&&!memcmp(body,commit,bytes));
    CHECK(!ServerReplyV2_HttpBody(envelope,20,&body,&bytes));
    CHECK(!ServerReplyV2_HttpBody(envelope,strlen(commit)+24,&body,&bytes));
    CHECK(CaptureV2_MakeS(frame,sizeof(frame),"TEST1",0));
    const char *provision="{\"protocolVersion\":2,\"captureSession\":\"00000001\",\"status\":\"provisioned\",\"captureIntervalSeconds\":900,\"packetSamples\":38}";
    CHECK(ServerReplyV2_Make(frame,16,provision,strlen(provision),reply,sizeof(reply))==20&&CaptureV2_Valid(reply,20));
    CHECK(FramQueue_Remove(&reboot,&bus,0));
    CHECK(FramQueue_Push(&reboot,&bus,frame,16)&&FramQueue_Remove(&reboot,&bus,0));
    CHECK(FramQueue_Push(&reboot,&bus,frame,16)&&reboot.state.count==1);
    CHECK(!FramQueue_Push(&reboot,&bus,reply,20));
    ++test_count;
}
void run_tests(void) {
    test_fram();if(failure_line)goto done;
    test_queue();if(failure_line)goto done;
    test_power_failure();if(failure_line)goto done;
    test_protocol_and_json();if(failure_line)goto done;
    test_sensor_resume();if(failure_line)goto done;
    test_gateway_boot_reset();if(failure_line)goto done;
    test_sensor_replay();if(failure_line)goto done;
    test_sensor_v2_commit();if(failure_line)goto done;
    test_gateway_v2_json();if(failure_line)goto done;
    test_v2_queue_and_receipts();
done:finished=1;
}
