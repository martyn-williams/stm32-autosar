#include "Fls.h"
#include "Eep.h"
#include <string.h>

/* Two disjoint ranges of the Renode external memory. The marker preserves
 * contents across CPU resets; bridge.py keeps them across Renode restarts. */
static void prepare(uintptr_t base, size_t size) {
    uint32_t *signature=(uint32_t *)(base+size);
    if (*signature != 0x53544d34u) {
        memset((void *)base,0xff,size);
        *signature=0x53544d34u;
    }
}
enum access { ERASE, WRITE, READ, COMPARE, BLANK };
static Std_ReturnType access_region(uintptr_t base,uint32_t capacity,uint32_t offset,
                                    void *data,uint32_t size,enum access op) {
    if (offset>capacity || size>capacity-offset) return E_NOT_OK;
    uint8_t *p=(uint8_t *)(base+offset);
    switch (op) {
    case ERASE: memset(p,0xff,size); break;
    case WRITE:
        if (base==0x60000000u)
            for (uint32_t i=0;i<size;++i)
                if ((p[i] & ((uint8_t *)data)[i]) != ((uint8_t *)data)[i]) return E_NOT_OK;
        memcpy(p,data,size); break;
    case READ: memcpy(data,p,size); break;
    case COMPARE: if (memcmp(p,data,size)) return E_NOT_OK; break;
    case BLANK: for (uint32_t i=0;i<size;++i) if (p[i]!=0xff) return E_NOT_OK; break;
    }
    return E_OK;
}
void Fls_AcInit(void) { prepare(0x60000000u,8192); }
Std_ReturnType Fls_AcErase(Fls_AddressType a, Fls_LengthType len) {
    return access_region(0x60000000u,8192,a-0x60000000u,NULL,len,ERASE);
}
Std_ReturnType Fls_AcBlankCheck(Fls_AddressType a, Fls_LengthType len) {
    return access_region(0x60000000u,8192,a-0x60000000u,NULL,len,BLANK);
}
Std_ReturnType Fls_AcWrite(Fls_AddressType a, const uint8_t *p, Fls_LengthType len) {
    return access_region(0x60000000u,8192,a-0x60000000u,(void *)p,len,WRITE);
}
Std_ReturnType Fls_AcCompare(Fls_AddressType a, uint8_t *p, Fls_LengthType len) {
    return access_region(0x60000000u,8192,a-0x60000000u,(void *)p,len,COMPARE);
}
Std_ReturnType Fls_AcRead(Fls_AddressType a, uint8_t *p, Fls_LengthType len) {
    return access_region(0x60000000u,8192,a-0x60000000u,(void *)p,len,READ);
}
void Eep_AcInit(void) { prepare(0x60004000u,4096); }
Std_ReturnType Eep_AcErase(Eep_AddressType a, Eep_LengthType len) {
    return access_region(0x60004000u,4096,a,NULL,len,ERASE);
}
Std_ReturnType Eep_AcBlankCheck(Eep_AddressType a, Eep_LengthType len) {
    return access_region(0x60004000u,4096,a,NULL,len,BLANK);
}
Std_ReturnType Eep_AcWrite(Eep_AddressType a, const uint8_t *p, Eep_LengthType len) {
    return access_region(0x60004000u,4096,a,(void *)p,len,WRITE);
}
Std_ReturnType Eep_AcCompare(Eep_AddressType a, uint8_t *p, Eep_LengthType len) {
    return access_region(0x60004000u,4096,a,(void *)p,len,COMPARE);
}
Std_ReturnType Eep_AcRead(Eep_AddressType a, uint8_t *p, Eep_LengthType len) {
    return access_region(0x60004000u,4096,a,(void *)p,len,READ);
}
boolean Fls_AcIsIdle(void) { return TRUE; }
