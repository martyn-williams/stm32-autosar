#include "EcuM.h"
#include "EcuM_Externals.h"
#include "CanIf.h"
#include "FreeRTOS.h"
#include "task.h"
#include "ComM.h"
#include "LinIf.h"
#include "LinGw.h"
#include "Dio.h"
#include "NetMem.h"
#include "Std_Critical.h"

static volatile uint32_t milliseconds;
void vApplicationTickHook(void) { ++milliseconds; }
imask_t Std_EnterCritical(void) {
    imask_t mask;
    __asm volatile("mrs %0, primask\ncpsid i" : "=r"(mask) :: "memory");
    return mask;
}
void Std_ExitCritical(imask_t mask) {
    __asm volatile("msr primask, %0" :: "r"(mask) : "memory");
}
volatile uint32_t startupPhase;
static void ecu_task(void *arg) {
    (void)arg;
    Net_MemInit();
    startupPhase = 1;
    EcuM_Init();
    startupPhase = 2;
    EcuM_StartupTwo();

    extern void Boot_CheckServices(void);
    Boot_CheckServices();
    for (unsigned i=0; i<3; ++i) {
        ComM_CommunicationAllowed(i, TRUE);
    }
    startupPhase = 3;
    ComM_RequestComMode(0, COMM_FULL_COMMUNICATION);
    if (LinIf_WakeUp(0) != E_OK) __builtin_trap();
    uint32_t last = 0;
    for (;;) {
        EcuM_BswServiceFast();
        if (milliseconds - last >= 10) {
            last += 10;
            EcuM_BswService();
            LinGw_MainFunction();
        }
    }
}
extern uint32_t _data_load, _data, _edata, _bss, _end;
void reset(void)
{
    uint32_t *source = &_data_load;
    for (uint32_t *p = &_data; p < &_edata; ++p) *p = *source++;
    for (uint32_t *p = &_bss; p < &_end; ++p) *p = 0;
    if (xTaskCreate(ecu_task,"ECU",1024,NULL,2,NULL) != pdPASS) __builtin_trap();
    vTaskStartScheduler();
    __builtin_trap();
}
void vPortSVCHandler(void), xPortPendSVHandler(void), xPortSysTickHandler(void);
__attribute__((section(".vectors"),used))
const uintptr_t vectors[16] = {[0]=0x20020000,[1]=(uintptr_t)reset,[11]=(uintptr_t)vPortSVCHandler,[14]=(uintptr_t)xPortPendSVHandler,[15]=(uintptr_t)xPortSysTickHandler};
