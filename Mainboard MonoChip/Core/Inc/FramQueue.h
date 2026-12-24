#ifndef FRAM_QUEUE_H
#define FRAM_QUEUE_H
#include "DeliveryFrame.h"
#include "NetworkProtocol.h"
#define FRAM_QUEUE_MAGIC 0x51465232UL
#define FRAM_QUEUE_BASE 512UL
#define FRAM_QUEUE_SLOT_SIZE 256UL
#define FRAM_QUEUE_CAPACITY ((FRAM_MEMORY_SIZE - FRAM_QUEUE_BASE) / FRAM_QUEUE_SLOT_SIZE)
typedef struct {
    uint32_t magic, version, generation, readIndex, writeIndex, count, recentNext;
    uint32_t recentCrc[16];
    uint16_t recentLength[16];
    uint16_t recentSlot[16]; /* 0xFFFF means already committed by the server */
    uint8_t reserved[96];
    uint32_t crc;
} FramQueueState;
typedef struct { uint8_t bytes[252]; uint32_t crc; } FramQueueRecord;
typedef struct { FramQueueState state; uint8_t ready; } FramQueue;
_Static_assert(sizeof(FramQueueState) == 256, "Queue journal layout");
_Static_assert(sizeof(FramQueueRecord) == 256, "Queue record layout");
static inline uint32_t FramQueue_Address(uint32_t index) { return FRAM_QUEUE_BASE + index * FRAM_QUEUE_SLOT_SIZE; }
/* CRC(data || CRC(data)) has a fixed residue. Exclude the appended checksum
   for network frames. Native V/D/S frames retain all their capture data. */
static inline uint32_t FramQueue_Fingerprint(const uint8_t *frame,uint16_t length) {
    return FRAM_Crc32(frame,length-(frame[0]==NETWORK_MAGIC ||
        (length==CAPTURE_V2_M_SIZE && frame[0]=='M' && frame[1]==2) ? 4U:0U));
}
/* Only JOIN events and addressed capture parts belong in the durable queue.
   Offers, discovery requests and acknowledgements are never uploaded. */
static inline uint16_t FramQueue_FrameLength(const uint8_t *p,size_t available) {
    if(p && available>=NETWORK_HEADER_SIZE && p[0]==NETWORK_MAGIC)
        return p[2]==NETWORK_JOIN || p[2]==NETWORK_DATA ? (uint16_t)(44U+p[5]) : 0;
    return DeliveryFrame_Length(p,available);
}
static inline int FramQueue_FrameValid(const uint8_t *p,uint16_t length) {
    if(!p || length<2) return 0;
    return p[0]==NETWORK_MAGIC
        ? Network_Valid(p,length) && (p[2]==NETWORK_JOIN || p[2]==NETWORK_DATA)
        : DeliveryFrame_Valid(p,length);
}
static inline int FramQueue_Commit(FramQueue *q, I2C_HandleTypeDef *bus) {
    if (FRAM_JournalSave(bus, 0, &q->state, sizeof(q->state)) != HAL_OK) {
        /* Do not continue on uncertain durable state; reload after restart. */
        q->ready = 0; return 0;
    }
    return 1;
}
static inline int FramQueue_Init(FramQueue *q, I2C_HandleTypeDef *bus) {
    memset(q, 0, sizeof(*q));
    int result = FRAM_JournalLoad(bus, 0, FRAM_QUEUE_MAGIC, &q->state, sizeof(q->state));
    if (result < 0) return 0;
    if (!result) {
        q->state.magic = FRAM_QUEUE_MAGIC; q->state.version = 1;
        if (!FramQueue_Commit(q, bus)) return 0;
    }
    if (q->state.readIndex >= FRAM_QUEUE_CAPACITY || q->state.writeIndex >= FRAM_QUEUE_CAPACITY ||
        q->state.count > FRAM_QUEUE_CAPACITY || q->state.recentNext >= 16 ||
        (q->state.readIndex + q->state.count) % FRAM_QUEUE_CAPACITY != q->state.writeIndex) return 0;
    q->ready = 1; return 1;
}
/* Explicit boot policy: discard pending records and duplicate history.
   Replace both journals so an older generation cannot restore the old queue. */
static inline int FramQueue_Reset(FramQueue *q, I2C_HandleTypeDef *bus) {
    memset(q, 0, sizeof(*q));
    q->state.magic = FRAM_QUEUE_MAGIC; q->state.version = 1;
    if (!FramQueue_Commit(q, bus) || !FramQueue_Commit(q, bus)) return 0;
    return FramQueue_Init(q, bus);
}
/* Success includes a verified duplicate: never enqueue a retry twice. */
static inline int FramQueue_Push(FramQueue *q, I2C_HandleTypeDef *bus, const void *packet, uint16_t length) {
    const uint8_t *frame=packet;
    if (!q->ready || !FramQueue_FrameValid(frame, length)) return 0;
    /* Two-part captures must use the atomic batch API below. */
    if(frame[0]==NETWORK_MAGIC && frame[2]==NETWORK_DATA && frame[4]!=1) return 0;
    if(frame[0]==NETWORK_MAGIC && frame[2]==NETWORK_DATA) {
        uint8_t logical[NETWORK_MAX_PACKET];
        uint16_t bytes=Network_Assemble(frame,length,NULL,0,logical);
        if(!bytes || !DeliveryFrame_Valid(logical,bytes)) return 0;
    }
    uint32_t fingerprint = FramQueue_Fingerprint(frame,length);
    FramQueueRecord record = {0}; memcpy(record.bytes, packet, length);
    record.crc = FRAM_Crc32(record.bytes, sizeof(record.bytes));
    for (unsigned i = 0; i < 16; ++i) {
        if (q->state.recentLength[i] != length || q->state.recentCrc[i] != fingerprint) continue;
        uint32_t slot = q->state.recentSlot[i];
        if (slot == 0xFFFFU) return 1;
        if (slot >= FRAM_QUEUE_CAPACITY || (slot + FRAM_QUEUE_CAPACITY - q->state.readIndex) % FRAM_QUEUE_CAPACITY >= q->state.count) return 0;
        /* A retry also repairs any damaged copy before acknowledging custody. */
        return FRAM_WriteVerified(bus, FramQueue_Address(slot), &record, sizeof(record)) == HAL_OK;
    }
    for (uint32_t i = 0; i < q->state.count; ++i) {
        uint32_t address = FramQueue_Address((q->state.readIndex + i) % FRAM_QUEUE_CAPACITY), crc;
        if (FRAM_ReadStruct(bus, address + 252, &crc, sizeof(crc)) != HAL_OK) return 0;
        if (crc == record.crc) {
            uint8_t existing[32]; int equal = 1;
            for (unsigned offset = 0; offset < sizeof(record); offset += sizeof(existing)) {
                if (FRAM_ReadData(bus, address + offset, existing, sizeof(existing)) != HAL_OK) return 0;
                if (memcmp((const uint8_t *)&record + offset, existing, sizeof(existing))) { equal = 0; break; }
            }
            if (equal) return 1;
        }
    }
    if (q->state.count == FRAM_QUEUE_CAPACITY) return 0;
    if (FRAM_WriteVerified(bus, FramQueue_Address(q->state.writeIndex), &record, sizeof(record)) != HAL_OK) return 0;
    q->state.recentSlot[q->state.recentNext] = (uint16_t)q->state.writeIndex;
    q->state.writeIndex = (q->state.writeIndex + 1) % FRAM_QUEUE_CAPACITY;
    ++q->state.count;
    q->state.recentCrc[q->state.recentNext] = fingerprint;
    q->state.recentLength[q->state.recentNext] = length;
    q->state.recentNext = (q->state.recentNext + 1) % 16;
    return FramQueue_Commit(q, bus);
}
static inline int FramQueue_PeekAt(FramQueue *q, I2C_HandleTypeDef *bus, uint32_t offset, FramQueueRecord *record) {
    if (!q->ready || offset>=q->state.count) return 0;
    if (FRAM_ReadStruct(bus, FramQueue_Address((q->state.readIndex+offset)%FRAM_QUEUE_CAPACITY), record, sizeof(*record)) != HAL_OK) return 0;
    return record->crc == FRAM_Crc32(record->bytes, sizeof(record->bytes)) &&
           FramQueue_FrameValid(record->bytes, FramQueue_FrameLength(record->bytes, sizeof(record->bytes)));
}
static inline int FramQueue_Peek(FramQueue *q, I2C_HandleTypeDef *bus, FramQueueRecord *record) {
    return FramQueue_PeekAt(q,bus,0,record);
}
/* Commit both transport parts together. A partial write never publishes half a
   logical packet. Duplicate custody also requires both durable parts. */
static __attribute__((noinline)) int FramQueue_NetworkValid(const uint8_t *first,uint16_t firstLength,
        const uint8_t *second,uint16_t secondLength) {
    uint8_t logical[NETWORK_MAX_PACKET];
    uint16_t bytes=Network_Assemble(first,firstLength,second,secondLength,logical);
    return bytes && DeliveryFrame_Valid(logical,bytes);
}
/* Separate lifetimes keep a single 256-byte record on the Cortex-M0+ stack. */
static __attribute__((noinline)) int FramQueue_WriteFrame(I2C_HandleTypeDef *bus,uint32_t slot,const uint8_t *frame,uint16_t length) {
    FramQueueRecord record={0};memcpy(record.bytes,frame,length);record.crc=FRAM_Crc32(record.bytes,sizeof(record.bytes));
    return FRAM_WriteVerified(bus,FramQueue_Address(slot),&record,sizeof(record))==HAL_OK;
}
static __attribute__((noinline)) int FramQueue_MatchesFrame(I2C_HandleTypeDef *bus,uint32_t slot,const uint8_t *frame,uint16_t length) {
    uint8_t existing[32];uint32_t address=FramQueue_Address(slot);
    for(unsigned offset=0;offset<252;offset+=sizeof(existing)) {
        unsigned count=252-offset;if(count>sizeof(existing))count=sizeof(existing);
        if(FRAM_ReadData(bus,address+offset,existing,count)!=HAL_OK)return -1;
        for(unsigned i=0;i<count;++i)if(existing[i]!=(offset+i<length?frame[offset+i]:0))return 0;
    }
    return 1;
}
static __attribute__((noinline,unused)) int FramQueue_PushNetwork(FramQueue *q,I2C_HandleTypeDef *bus,
        const uint8_t *first,uint16_t firstLength,const uint8_t *second,uint16_t secondLength) {
    if(!q->ready || !Network_Valid(first,firstLength) || first[2]!=NETWORK_DATA || first[3]!=0) return 0;
    if(!FramQueue_NetworkValid(first,firstLength,second,secondLength))return 0;
    if(first[4]==1) return FramQueue_Push(q,bus,first,firstLength);
    uint32_t fingerprint=FramQueue_Fingerprint(first,firstLength);
    for(unsigned i=0;i<16;++i) {
        if(q->state.recentLength[i]!=firstLength || q->state.recentCrc[i]!=fingerprint) continue;
        uint32_t slot=q->state.recentSlot[i];
        if(slot==0xFFFFU) return 1;
        if(slot>=FRAM_QUEUE_CAPACITY) return 0;
        uint32_t offset=(slot+FRAM_QUEUE_CAPACITY-q->state.readIndex)%FRAM_QUEUE_CAPACITY;
        if(offset+1>=q->state.count) return 0;
        return FramQueue_WriteFrame(bus,slot,first,firstLength) &&
            FramQueue_WriteFrame(bus,(slot+1)%FRAM_QUEUE_CAPACITY,second,secondLength);
    }
    for(uint32_t offset=0;offset+1<q->state.count;++offset) {
        uint32_t slot=(q->state.readIndex+offset)%FRAM_QUEUE_CAPACITY,packetCrc;
        if(FRAM_ReadStruct(bus,FramQueue_Address(slot)+36,&packetCrc,sizeof(packetCrc))!=HAL_OK)return 0;
        if(packetCrc!=Network_U32(first+36))continue;
        /* Inspect the first 40 bytes before reading a whole duplicate. */
        uint8_t header[NETWORK_HEADER_SIZE];
        if(FRAM_ReadData(bus,FramQueue_Address(slot),header,sizeof(header))!=HAL_OK)return 0;
        if(memcmp(header,first,sizeof(header)))continue;
        int same=FramQueue_MatchesFrame(bus,slot,first,firstLength);if(same<0)return 0;if(!same)continue;
        same=FramQueue_MatchesFrame(bus,(slot+1)%FRAM_QUEUE_CAPACITY,second,secondLength);
        if(same!=1)return 0;
        /* Validate/repair both record checksums before confirming custody. */
        return FramQueue_WriteFrame(bus,slot,first,firstLength)&&
            FramQueue_WriteFrame(bus,(slot+1)%FRAM_QUEUE_CAPACITY,second,secondLength);
    }
    if(q->state.count>FRAM_QUEUE_CAPACITY-2) return 0;
    uint32_t firstSlot=q->state.writeIndex;
    if(!FramQueue_WriteFrame(bus,firstSlot,first,firstLength)||
       !FramQueue_WriteFrame(bus,(firstSlot+1)%FRAM_QUEUE_CAPACITY,second,secondLength))return 0;
    q->state.recentSlot[q->state.recentNext]=(uint16_t)firstSlot;
    q->state.recentCrc[q->state.recentNext]=fingerprint;q->state.recentLength[q->state.recentNext]=firstLength;
    q->state.recentNext=(q->state.recentNext+1)%16;
    q->state.writeIndex=(firstSlot+2)%FRAM_QUEUE_CAPACITY;q->state.count+=2;
    return FramQueue_Commit(q,bus);
}
static inline int FramQueue_RemoveMany(FramQueue *q,I2C_HandleTypeDef *bus,uint32_t count,int rememberReceipt) {
    if (!q->ready || !count || count>2 || count>q->state.count) return 0;
    FramQueueRecord head;
    if(!FramQueue_Peek(q,bus,&head)) return 0;
    if(head.bytes[0]==NETWORK_MAGIC && head.bytes[2]==NETWORK_DATA && head.bytes[4]==2) {
        uint8_t context[NETWORK_HEADER_SIZE];memcpy(context,head.bytes,sizeof(context));
        if(count!=2 || head.bytes[3]!=0 || !FramQueue_PeekAt(q,bus,1,&head) ||
           head.bytes[0]!=NETWORK_MAGIC || head.bytes[2]!=NETWORK_DATA || head.bytes[3]!=1 ||
           !Network_SamePacket(context,head.bytes)) return 0;
    } else if(count!=1) return 0;
    for(uint32_t offset=0;offset<count;++offset) {
        uint32_t slot=(q->state.readIndex+offset)%FRAM_QUEUE_CAPACITY;
        for (unsigned i = 0; i < 16; ++i) if (q->state.recentLength[i] && q->state.recentSlot[i] == slot) {
            if(rememberReceipt) q->state.recentSlot[i] = 0xFFFFU;
            else q->state.recentLength[i]=0; /* S/D retries must recover a lost P/C. */
        }
    }
    q->state.readIndex = (q->state.readIndex + count) % FRAM_QUEUE_CAPACITY;
    q->state.count-=count;
    return FramQueue_Commit(q, bus);
}
static inline int FramQueue_Remove(FramQueue *q,I2C_HandleTypeDef *bus,int rememberReceipt) {
    return FramQueue_RemoveMany(q,bus,1,rememberReceipt);
}
static inline int FramQueue_Pop(FramQueue *q, I2C_HandleTypeDef *bus) { return FramQueue_Remove(q,bus,1); }
/* The server may have lost an incomplete assembly after earlier V receipts.
   This journal stores CRCs rather than capture identities: invalidate the small
   receipt cache atomically with releasing D, so a full replay really reuploads V. */
static inline int FramQueue_ReplayHead(FramQueue *q,I2C_HandleTypeDef *bus) {
    if(!q->ready||!q->state.count) return 0;
    memset(q->state.recentLength,0,sizeof(q->state.recentLength));
    return FramQueue_Remove(q,bus,0);
}
#endif
