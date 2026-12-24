#ifndef BRASENS_NETWORK_HTTP_H
#define BRASENS_NETWORK_HTTP_H
#include "HttpDelivery.h"
#include "NetworkProtocol.h"
static inline int NetworkHttp_Join(const uint8_t *frame,uint16_t length,char *json,size_t size) {
    if(!Network_Valid(frame,length)||frame[2]!=NETWORK_JOIN)return 0;
    char sensor[25],board[20];Network_HexUid(sensor,frame+18);Network_CompactUid(board,frame+6);size_t used=0;
    return Delivery_Append(json,size,&used,"{\"type\":\"G\",\"key\":\"%.5s\",\"sensorUid\":\"%s\",\"mainboardKey\":\"%s\",\"associationGeneration\":%lu}",
        (const char *)frame+40,sensor,board,(unsigned long)Network_U32(frame+30));
}
/* Header comes from a validated durable data envelope. Forwarding identity is
   appended separately by MainboardHealth_Envelope. */
static inline int NetworkHttp_Metadata(char *json,size_t size,const uint8_t header[40]) {
    if(!header||header[0]!=NETWORK_MAGIC||header[1]!=NETWORK_VERSION||header[2]!=NETWORK_DATA||
       !Network_UidValid(header+18)||!Network_U32(header+30))return 0;
    size_t used=strlen(json);if(!used||used>=size||json[used-1]!='}')return 0;
    --used;char sensor[25];Network_HexUid(sensor,header+18);
    return Delivery_Append(json,size,&used,",\"sensorUid\":\"%s\",\"associationGeneration\":%lu}",sensor,(unsigned long)Network_U32(header+30));
}
#endif
