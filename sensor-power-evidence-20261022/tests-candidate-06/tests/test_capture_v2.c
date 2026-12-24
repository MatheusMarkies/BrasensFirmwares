#include "CaptureProtocolV2.h"
#include "SensorMeasurements.h"
volatile uint32_t test_count=0,failure_line=0,finished=0;
#define CHECK(x) do { if(!(x)) { failure_line=__LINE__;return; } } while(0)
void run_tests(void) {
    CaptureV2Identity id={"TEST1",0x12345678UL,0x10203040UL};
    uint8_t buffer[253]={0},copy[250],ack[8];uint8_t *frame=buffer+1;
    int16_t xyz[38*3];for(unsigned i=0;i<38*3;++i) xyz[i]=(int16_t)((int)i-57);
    xyz[0]=INT16_MIN;xyz[1]=INT16_MAX;
    CHECK(CaptureV2_Crc32("123456789",9)==0xCBF43926UL);
    uint32_t state=CaptureV2_CrcUpdate(0xFFFFFFFFUL,"1234",4);state=CaptureV2_CrcUpdate(state,"56789",5);
    CHECK((state^0xFFFFFFFFUL)==0xCBF43926UL);CHECK(CaptureV2_IdentityValid(&id));++test_count;

    uint16_t length=CaptureV2_MakeV(frame,250,&id,4096,0,xyz);
    CHECK(length==250);CHECK(CaptureV2_Valid(frame,length));CHECK(CaptureV2_U32(frame+8)==0x12345678UL);
    CHECK(CaptureV2_U32(frame+12)==0x10203040UL);CHECK((int16_t)CaptureV2_U16(frame+22)==INT16_MIN);
    CHECK((int16_t)CaptureV2_U16(frame+24)==INT16_MAX);
    CaptureV2Identity restored;CHECK(CaptureV2_ReadIdentity(frame,length,&restored));
    CHECK(!memcmp(id.key,restored.key,sizeof(id.key)) && id.session==restored.session && id.sequence==restored.sequence);
    CHECK(!CaptureV2_MakeV(frame,249,&id,4096,0,xyz));CHECK(!CaptureV2_MakeV(frame,250,&id,4096,1,xyz));
    CHECK(!CaptureV2_MakeV(frame,250,&id,4097,0,xyz));++test_count;

    length=CaptureV2_MakeV(frame,250,&id,39,38,xyz);CHECK(length==28);CHECK(CaptureV2_Valid(frame,length));
    CHECK(CaptureV2_U16(frame+20)==39);CHECK(!CaptureV2_Valid(frame,length-1));
    frame[7]=1;CHECK(!CaptureV2_Valid(frame,length));frame[7]=0;
    CaptureV2_Put16(frame+20,40);CHECK(!CaptureV2_Valid(frame,34));++test_count;

    CaptureV2Summary summary={id,3200,4096,4096.0f,33.5f,75.25f,0xCAFEBABEUL,3};
    CHECK(CaptureV2_MakeD(frame,250,&summary));CHECK(CaptureV2_ReadD(frame,36,&summary));
    CHECK(summary.temperature==33.5f && summary.battery==75.25f && summary.samples==4096);
    summary.battery=100.1f;CHECK(!CaptureV2_MakeD(frame,250,&summary));summary.flags=0;
    CHECK(CaptureV2_MakeD(frame,250,&summary));CHECK(CaptureV2_Float(frame+24)==0 && CaptureV2_Float(frame+28)==0);
    summary.flags=3;summary.battery=0;summary.temperature=0;CHECK(CaptureV2_MakeD(frame,250,&summary));
    summary.sensitivity=0;CHECK(!CaptureV2_MakeD(frame,250,&summary));summary.sensitivity=4096;++test_count;

    CHECK(CaptureV2_MakeS(frame,250,"TEST1",0));CHECK(CaptureV2_Valid(frame,16));CHECK(CaptureV2_U32(frame+8)==0);
    CHECK(CaptureV2_MakeP(frame,250,"TEST1",0,1));CHECK(CaptureV2_Valid(frame,20));
    frame[16]^=1;CHECK(!CaptureV2_Valid(frame,20));CHECK(!CaptureV2_MakeP(frame,250,"TEST1",1,1));
    CHECK(!CaptureV2_MakeP(frame,250,"TEST1",UINT32_MAX,0));++test_count;

    CHECK(CaptureV2_MakeC(frame,250,&id,summary.rawCrc32));CHECK(CaptureV2_CommitMatches(frame,24,&summary));
    CaptureV2Identity another=id;another.sequence++;
    CHECK(CaptureV2_MakeC(frame,250,&another,summary.rawCrc32));CHECK(!CaptureV2_CommitMatches(frame,24,&summary));
    CHECK(CaptureV2_MakeC(frame,250,&id,summary.rawCrc32+1));CHECK(!CaptureV2_CommitMatches(frame,24,&summary));
    CHECK(CaptureV2_MakeC(frame,250,&id,summary.rawCrc32));frame[12]^=1;CHECK(!CaptureV2_Valid(frame,24));++test_count;

    length=CaptureV2_MakeV(frame,250,&id,4096,0,xyz);memcpy(copy,frame,length);
    CaptureV2_MakeAck(ack,frame,length,'A');CHECK(CaptureV2_AckMatches(ack,8,frame,length,'A'));
    CHECK(!CaptureV2_AckMatches(ack,8,frame,length,'R'));CHECK(!CaptureV2_AckMatches(ack,7,frame,length,'A'));
    ack[1]=1;CHECK(!CaptureV2_AckMatches(ack,8,frame,length,'A'));
    CaptureV2_MakeAck(ack,frame,length,'R');CHECK(CaptureV2_AckMatches(ack,8,frame,length,'R'));
    frame[12]^=1;CHECK(!CaptureV2_AckMatches(ack,8,frame,length,'R'));
    CHECK(CaptureV2_Crc32(frame,length)!=CaptureV2_Crc32(copy,length));++test_count;
    uint16_t fifoBytes=0;uint8_t fifoStatus[3]={0xC4,0x2C,1};
    CHECK(Sensor_FifoBytes(fifoStatus,&fifoBytes) && fifoBytes==300);
    CHECK(!Sensor_FifoReady(fifoBytes,300) && Sensor_FifoReady(fifoBytes,50));
    fifoStatus[1]=0xFA;fifoStatus[2]=3;
    CHECK(Sensor_FifoBytes(fifoStatus,&fifoBytes) && fifoBytes==1018);
    CHECK(!Sensor_FifoReady(fifoBytes,300) && Sensor_FifoReady(fifoBytes,169) && !Sensor_FifoReady(fifoBytes,170));
    fifoStatus[1]=8;fifoStatus[2]=7;
    CHECK(Sensor_FifoBytes(fifoStatus,&fifoBytes) && fifoBytes==1800 && Sensor_FifoReady(fifoBytes,300));
    fifoStatus[1]=0xF8;CHECK(Sensor_FifoBytes(fifoStatus,&fifoBytes) && !Sensor_FifoReady(fifoBytes,300));
    fifoStatus[1]=0xF9;CHECK(!Sensor_FifoBytes(fifoStatus,&fifoBytes));
    fifoStatus[0]=0xC5;CHECK(!Sensor_FifoBytes(fifoStatus,&fifoBytes));
    CHECK(Sensor_TemperatureC(0xE190)==25.0 && Sensor_TemperatureC(0x1FB0)==-5.0);
    CHECK(Sensor_TemperatureC(0x1000)==-256.0 && Sensor_TemperatureC(0)==0.0);
    float soc=-1;CHECK(Sensor_SocPercent(0,&soc) && soc==0);
    CHECK(Sensor_SocPercent(25600,&soc) && soc==100);
    CHECK(Sensor_SocPercent(19264,&soc) && soc==75.25f);
    CHECK(!Sensor_SocPercent(25601,&soc) && soc==75.25f);++test_count;
    finished=1;
}
