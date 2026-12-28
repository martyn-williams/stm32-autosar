#include "Port.h"
#include "Port_Priv.h"
#include "Dio.h"
#include "Dio_Priv.h"
#include "Dio_Cfg.h"
#include "CanIf.h"
#include "CanSM_CanIf.h"
#include "Dcm.h"
#include "Fee.h"
#include "Std_Timer.h"
#include "FreeRTOS.h"
#include "task.h"

static volatile uint32_t *gpio(uint8_t port) {
    return (volatile uint32_t *)(0x40020000u + port * 0x400u);
}
/* PB8/PB9 = CAN1, PB12/PB13 = CAN2, PD12 = status LED, PD13 = LIN activity LED, PA2/PA3 = USART2 (lin1). */
static const Port_PortPinConfigType pins[] = {
    {.port=1,.pin=8,.pinMode=2,.mode=9}, {.port=1,.pin=9,.pinMode=2,.mode=9},
    {.port=1,.pin=12,.pinMode=2,.mode=9}, {.port=1,.pin=13,.pinMode=2,.mode=9},
    {.port=3,.pin=12,.pinMode=1}, {.port=3,.pin=13,.pinMode=1},
    {.port=0,.pin=2,.pinMode=2,.mode=7}, {.port=0,.pin=3,.pinMode=2,.mode=7}
};
const Port_ConfigType Port_Config = {pins,ARRAY_SIZE(pins)};
void PortAc_PinInit(Port_PinType id, const Port_PortPinConfigType *p) {
    (void)id;
    *(volatile uint32_t *)0x40023830 |= 1u << p->port;
    volatile uint32_t *regs = gpio(p->port);
    unsigned shift = p->pin * 2;
    regs[0] = (regs[0] & ~(3u << shift)) | ((uint32_t)p->pinMode << shift);
    unsigned bank = 8 + p->pin / 8;
    shift = (p->pin % 8) * 4;
    regs[bank] = (regs[bank] & ~(15u << shift)) | ((uint32_t)p->mode << shift);
}
static const Dio_ChannelConfigType leds[] = {
    [DIO_CHANNEL_STATUS_LED] = {.port=3,.pin=12}, [DIO_CHANNEL_LIN_LED] = {.port=3,.pin=13}
};
const Dio_ConfigType Dio_Config = {leds,ARRAY_SIZE(leds)};
void DioAc_WriteChannel(Dio_ChannelType id,const Dio_ChannelConfigType *p,Dio_LevelType level) {
    (void)id;
    gpio(p->port)[6] = 1u << (p->pin + (level ? 0 : 16));
}
Dio_LevelType DioAc_ReadChannel(Dio_ChannelType id,const Dio_ChannelConfigType *p) {
    (void)id;
    return (gpio(p->port)[4] >> p->pin) & 1;
}
static CanTrcv_TrcvModeType transceivers[3] = {
    CANTRCV_TRCVMODE_SLEEP, CANTRCV_TRCVMODE_SLEEP, CANTRCV_TRCVMODE_SLEEP
};
Std_ReturnType CanIf_SetTrcvMode(uint8_t id, CanTrcv_TrcvModeType next) {
    if (id>=ARRAY_SIZE(transceivers) || next>CANTRCV_TRCVMODE_NORMAL) return E_NOT_OK;
    transceivers[id]=next;
    CanSM_TransceiverModeIndication(id,next);
    return E_OK;
}
Std_ReturnType CanIf_GetTrcvMode(uint8_t id, CanTrcv_TrcvModeType *value) {
    if (id>=ARRAY_SIZE(transceivers) || !value) return E_NOT_OK;
    *value=transceivers[id]; return E_OK;
}
volatile Dcm_SesCtrlType diagnosticSession = DCM_DEFAULT_SESSION;
void Dcm_SessionChangeIndication(Dcm_SesCtrlType old, Dcm_SesCtrlType next, boolean timeout) {
    (void)old; (void)timeout; diagnosticSession=next;
}
volatile uint32_t feePanic;
void Fee_PanicUserAction(uint8_t fault) { feePanic = 0x100u | fault; __builtin_trap(); }
std_time_t Std_GetTime(void) { return (std_time_t)xTaskGetTickCount()*1000u; }

#include "Mcu.h"
#include "Det.h"
#include "RoD.h"
#include "SomeIpXf.h"
#include "Std_Critical.h"
#include "mbedtls/entropy.h"
#include <string.h>
void Mcu_Init(const Mcu_ConfigType *cfg) {
    (void)cfg;
    *(volatile uint32_t *)0x40023834 |= 1u<<6; /* AHB2 RNG clock */
    *(volatile uint32_t *)0x50060800 = 4;       /* RNGEN */
}
int mbedtls_hardware_poll(void *ctx,unsigned char *out,size_t len,size_t *olen) {
    (void)ctx;
    *olen=0;
    volatile uint32_t *rng=(volatile uint32_t *)0x50060800;
    while (*olen<len) {
        unsigned timeout=10000;
        while (!(rng[1]&1) && --timeout) {}
        if (!timeout || (rng[1]&6)) return MBEDTLS_ERR_ENTROPY_SOURCE_FAILED;
        uint32_t word=rng[2];
        size_t n=len-*olen<4 ? len-*olen : 4;
        memcpy(out+*olen,&word,n); *olen+=n;
    }
    return 0;
}
const char *volatile completedModules[64];
volatile unsigned completedCount;
void Boot_Completed(const char *name) {
    if (completedCount >= ARRAY_SIZE(completedModules)) __builtin_trap();
    completedModules[completedCount++]=name;
}
extern const RoD_ConfigType RoD_AppSimConfig;
void Boot_CheckServices(void) {
    const void *version;
    uint16_t size;
    uint8_t wire,decoded;
    Dio_WriteChannel(DIO_CHANNEL_STATUS_LED,STD_HIGH);
    Boot_Completed("Dio");
    if (Rod_ReadData(&RoD_AppSimConfig,0,&version,&size)!=E_OK || size!=2) __builtin_trap();
    Boot_Completed("RoD");
    if (SomeIpXf_EncodeByte(&wire,1,*(const uint8_t *)version)!=1 ||
        SomeIpXf_DecodeByte(&wire,1,&decoded)!=1 || decoded!=1) __builtin_trap();
    Boot_Completed("SomeIpXf");
}
