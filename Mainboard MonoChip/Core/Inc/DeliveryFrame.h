#ifndef BRASENS_DELIVERY_FRAME_H
#define BRASENS_DELIVERY_FRAME_H
#include "DeliveryProtocol.h"
#include "CaptureProtocolV2.h"
/* Accept only sensor-to-gateway frames; P/C/K are server replies, never queue data. */
static inline uint16_t DeliveryFrame_Length(const uint8_t *p,size_t available) {
    if(!p || available<2) return 0;
    if(p[1]==2) return p[0]=='V'||p[0]=='D'||p[0]=='S'||p[0]=='M' ? CaptureV2_Length(p,available) : 0;
    return Delivery_Length(p[0]);
}
static inline int DeliveryFrame_Valid(const uint8_t *p,uint16_t length) {
    return p && length>=2 && DeliveryFrame_Length(p,length)==length &&
        (p[1]==2 ? CaptureV2_Valid(p,length) : Delivery_Valid(p,length));
}
static inline void DeliveryFrame_Receipt(uint8_t out[8],const uint8_t *p,uint16_t length,char type) {
    if(p[1]==2) CaptureV2_MakeAck(out,p,length,type);
    else { Delivery_MakeAck(out,p,length);out[0]=(uint8_t)type; }
}
#endif
