#ifndef HTTP_DELIVERY_H
#define HTTP_DELIVERY_H
#include "DeliveryProtocol.h"
#include <stdio.h>
#include <stdarg.h>
#include <stdlib.h>
static inline int Delivery_Append(char *out, size_t size, size_t *used, const char *format, ...) {
    if (*used >= size) return 0;
    va_list args; va_start(args, format);
    int n = vsnprintf(out + *used, size - *used, format, args); va_end(args);
    if (n < 0 || (size_t)n >= size - *used) return 0;
    *used += (size_t)n; return 1;
}
static inline int Delivery_Json(const void *packet, uint16_t length, char *out, size_t size) {
    size_t used = 0;
    if (!Delivery_Valid(packet, length)) return 0;
    if (*(const char *)packet == 'V') {
        const Transmission_VibrationPackage *v = packet;
        if (!Delivery_Append(out, size, &used, "{\"type\":\"V\",\"key\":\"%.5s\",\"start\":%u,\"end\":%u,\"dataPackage\":[", v->key, v->start, v->end)) return 0;
        for (unsigned i = 0; i < (unsigned)(v->end - v->start); ++i) {
            if (!Delivery_Append(out, size, &used, "%s{\"x\":%d,\"y\":%d,\"z\":%d}", i ? "," : "",
                                 v->dataPackage[i].x, v->dataPackage[i].y, v->dataPackage[i].z)) return 0;
        }
        return Delivery_Append(out, size, &used, "]}");
    }
    const Transmission_Data *d = packet;
    return Delivery_Append(out, size, &used,
        "{\"type\":\"D\",\"key\":\"%.5s\",\"rms_accel\":[%.6g,%.6g,%.6g],\"rms_vel\":[%.6g,%.6g,%.6g],\"temperature\":%.6g,\"battery\":%.6g,\"sample_rate\":%u,\"total_samples\":%u,\"sensitivity\":%.6g}",
        d->key, d->rms_accel[0], d->rms_accel[1], d->rms_accel[2], d->rms_vel[0], d->rms_vel[1], d->rms_vel[2],
        d->temperature, d->battery, d->sample_rate, d->total_samples, d->sensitivity);
}
/* Wait for a complete URC; a bare AT 'OK' says nothing about HTTP persistence. */
static inline int Delivery_HttpStatus(const char *text) {
    const char *p = strstr(text, "+HTTPACTION:");
    if (!p) return 0;
    const char *end = strpbrk(p, "\r\n");
    if (!end) return 0;
    p += 12; char *next;
    unsigned long method = strtoul(p, &next, 10);
    if (next == p || next >= end || *next != ',' || method != 1) return 0;
    p = next + 1; unsigned long status = strtoul(p, &next, 10);
    if (next == p || next >= end || *next != ',' || status < 100 || status > 999) return 0;
    p = next + 1; (void)strtoul(p, &next, 10);
    if (next == p) return 0;
    while (next < end && *next == ' ') ++next;
    return next == end ? (int)status : 0;
}
/* V is saved with 200; the current backend creates D with 201. */
static inline int Delivery_HttpCommitted(unsigned status) { return status == 200 || status == 201; }
#endif
