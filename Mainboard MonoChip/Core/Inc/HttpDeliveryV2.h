#ifndef BRASENS_HTTP_DELIVERY_V2_H
#define BRASENS_HTTP_DELIVERY_V2_H
#include "HttpDelivery.h"
#include "CaptureProtocolV2.h"

/* Bounded conversion of validated native frames. Missing secondary measurements
 * remain JSON null. Raw CRC is computed from original int16 little-endian bytes. */
static inline int CaptureV2_Json(const uint8_t *frame,uint16_t length,char *out,size_t size) {
    size_t used=0;CaptureV2Identity id;
    if(!out || !CaptureV2_Valid(frame,length) || !CaptureV2_ReadIdentity(frame,length,&id)) return 0;
    if(frame[0]=='S') return Delivery_Append(out,size,&used,
        "{\"type\":\"S\",\"key\":\"%.5s\",\"protocolVersion\":2,\"previousSession\":\"%08lx\"}",id.key,(unsigned long)id.session);
    if(frame[0]!='V' && frame[0]!='D' && frame[0]!='M') return 0;
    if(!Delivery_Append(out,size,&used,
        "{\"type\":\"%c\",\"key\":\"%.5s\",\"protocolVersion\":2,\"captureSession\":\"%08lx\",\"captureSequence\":%lu",
        frame[0],id.key,(unsigned long)id.session,(unsigned long)id.sequence)) return 0;
    if(frame[0]=='V') {
        uint16_t samples=CaptureV2_U16(frame+16),start=CaptureV2_U16(frame+18),end=CaptureV2_U16(frame+20);
        uint32_t crc=CaptureV2_Crc32(frame+22,(end-start)*6U);
        if(!Delivery_Append(out,size,&used,",\"total_samples\":%u,\"start\":%u,\"end\":%u,\"packetCrc32\":%lu,\"dataPackage\":[",
                           samples,start,end,(unsigned long)crc)) return 0;
        for(unsigned i=0;i<(unsigned)(end-start);++i) {
            const uint8_t *xyz=frame+22+i*6U;
            if(!Delivery_Append(out,size,&used,"%s{\"x\":%d,\"y\":%d,\"z\":%d}",i ? "," : "",
                (int16_t)CaptureV2_U16(xyz),(int16_t)CaptureV2_U16(xyz+2),(int16_t)CaptureV2_U16(xyz+4))) return 0;
        }
        return Delivery_Append(out,size,&used,"]}");
    }
    if(frame[0]=='M') {
        CaptureV2Metrics metrics;
        if(!CaptureV2_ReadM(frame,length,&metrics))return 0;
        CaptureV2Summary *summary=&metrics.summary;
        if(!Delivery_Append(out,size,&used,
            ",\"total_samples\":%u,\"sample_rate\":%u,\"sensitivity\":%.9g,\"rawCrc32\":%lu,\"temperature\":",
            summary->samples,summary->sampleRate,summary->sensitivity,(unsigned long)summary->rawCrc32))return 0;
        if(summary->flags&CAPTURE_V2_TEMPERATURE_VALID) {
            if(!Delivery_Append(out,size,&used,"%.9g",summary->temperature))return 0;
        } else if(!Delivery_Append(out,size,&used,"null"))return 0;
        if(!Delivery_Append(out,size,&used,",\"battery\":"))return 0;
        if(summary->flags&CAPTURE_V2_BATTERY_VALID) {
            if(!Delivery_Append(out,size,&used,"%.9g,\"batterySource\":\"max17048\"",summary->battery))return 0;
        } else if(!Delivery_Append(out,size,&used,"null"))return 0;
        if(!Delivery_Append(out,size,&used,
            ",\"rmsAccel\":[%.9g,%.9g,%.9g],\"rmsVel\":[%.9g,%.9g,%.9g],\"peakAccel\":[%.9g,%.9g,%.9g],\"anomalyScore\":%.9g,\"lastFullSession\":",
            metrics.rmsAccel[0],metrics.rmsAccel[1],metrics.rmsAccel[2],metrics.rmsVel[0],metrics.rmsVel[1],metrics.rmsVel[2],
            metrics.peakAccel[0],metrics.peakAccel[1],metrics.peakAccel[2],metrics.anomalyScore))return 0;
        if(summary->flags&CAPTURE_V2_METRICS_REFERENCE_VALID) {
            if(!Delivery_Append(out,size,&used,"\"%08lx\",\"lastFullSequence\":%lu",
                (unsigned long)metrics.referenceSession,(unsigned long)metrics.referenceSequence))return 0;
        } else if(!Delivery_Append(out,size,&used,"null,\"lastFullSequence\":null"))return 0;
        return Delivery_Append(out,size,&used,",\"reasonFlags\":%u,\"detectorVersion\":%u,\"metricsCrc32\":%lu}",
            metrics.reasonFlags,metrics.detectorVersion,(unsigned long)CaptureV2_U32(frame+88));
    }
    CaptureV2Summary summary;
    if(!CaptureV2_ReadD(frame,length,&summary) || !Delivery_Append(out,size,&used,
        ",\"total_samples\":%u,\"sample_rate\":%u,\"sensitivity\":%.9g,\"rawCrc32\":%lu,\"temperature\":",
        summary.samples,summary.sampleRate,summary.sensitivity,(unsigned long)summary.rawCrc32)) return 0;
    if(summary.flags&CAPTURE_V2_TEMPERATURE_VALID) {
        if(!Delivery_Append(out,size,&used,"%.9g",summary.temperature)) return 0;
    } else if(!Delivery_Append(out,size,&used,"null")) return 0;
    if(!Delivery_Append(out,size,&used,",\"battery\":")) return 0;
    if(summary.flags&CAPTURE_V2_BATTERY_VALID) {
        if(!Delivery_Append(out,size,&used,"%.9g,\"batterySource\":\"max17048\"",summary.battery)) return 0;
    } else if(!Delivery_Append(out,size,&used,"null")) return 0;
    return Delivery_Append(out,size,&used,"}");
}
#endif
