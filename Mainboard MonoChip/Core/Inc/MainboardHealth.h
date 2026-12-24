#ifndef BRASENS_MAINBOARD_HEALTH_H
#define BRASENS_MAINBOARD_HEALTH_H
#include <stdint.h>
#include <stddef.h>
#include <stdio.h>
#include <string.h>

#define MAINBOARD_HEALTH_INTERVAL_MS 600000UL
#define MAINBOARD_HEALTH_RETRY_MS 30000UL
#define MAINBOARD_KEY_SIZE 28U

static inline int MainboardHealth_Key(char *out, size_t size, uint32_t a, uint32_t b, uint32_t c) {
    int used=snprintf(out,size,"MB-%08lx%08lx%08lx",(unsigned long)a,(unsigned long)b,(unsigned long)c);
    return used==27 && (size_t)used<size;
}

/* The radio payload and its CRC stay intact; only the HTTP envelope gains identity. */
static inline int MainboardHealth_Envelope(char *json,size_t size,const char *key) {
    size_t used=strlen(json);
    size_t keyLength=key?strlen(key):0;
    if(!used || json[used-1]!='}' || (keyLength!=27 && keyLength!=19) || used>=size || strncmp(key,"MB-",3)) return 0;
    for(size_t i=3;i<keyLength;++i) {
        char c=key[i];
        if(keyLength==27) {if(!((c>='0'&&c<='9')||(c>='a'&&c<='f')||(c>='A'&&c<='F')))return 0;}
        else if(!((c>='0'&&c<='9')||(c>='a'&&c<='z')||(c>='A'&&c<='Z')||c=='_'||c=='-'))return 0;
    }
    int added=snprintf(json+used-1,size-used+1,",\"mainboardKey\":\"%s\"}",key);
    return added>0 && (size_t)added<size-used+1;
}

static inline int MainboardHealth_Due(uint32_t now,uint32_t lastProof,uint32_t lastAttempt,
                                    uint8_t proved,uint8_t attempted,uint32_t pending) {
    return !pending && (!proved || (uint32_t)(now-lastProof)>=MAINBOARD_HEALTH_INTERVAL_MS)
        && (!attempted || (uint32_t)(now-lastAttempt)>=MAINBOARD_HEALTH_RETRY_MS);
}
#endif
