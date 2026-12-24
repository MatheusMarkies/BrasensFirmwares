#ifndef BRASENS_SENSOR_MEASUREMENTS_H
#define BRASENS_SENSOR_MEASUREMENTS_H
#include <stdint.h>
#define KX122_FIFO_MAX_BYTES_16BIT 2040U /* Datasheet: 340 complete XYZ sets. */
static inline int Sensor_FifoBytes(const uint8_t status[3],uint16_t *bytes) {
    if(!status || !bytes || (status[0]&0xC0U)!=0xC0U || (status[0]&3U)!=0) return 0;
    uint16_t count=(uint16_t)(status[1]|((uint16_t)(status[2]&7U)<<8));
    /* The hardware reports bytes, including intermediate byte counts. A read
     * request is bounded by the number of complete six-byte XYZ sets. */
    if(count>KX122_FIFO_MAX_BYTES_16BIT) return 0;
    *bytes=count;return 1;
}
static inline int Sensor_FifoReady(uint16_t bytes,uint16_t samples) {
    return samples && samples<=340U && bytes<KX122_FIFO_MAX_BYTES_16BIT && bytes>=(uint32_t)samples*6U;
}
static inline double Sensor_TemperatureC(uint16_t raw) {
    return (double)(raw&0x0FFFU)/16.0 - ((raw&0x1000U) ? 256.0 : 0.0);
}
static inline int Sensor_SocPercent(uint16_t raw,float *percent) {
    if(!percent || raw>25600U) return 0;
    *percent=(float)raw/256.0f;return 1;
}
#endif
