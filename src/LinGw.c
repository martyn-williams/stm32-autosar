/* Schedule table control of the CAN <-> LIN UDS gateway (can3 <-> lin1). PduR calls these hooks for
 * the gateway routes in config/PduR.json. The other CanTp channels do not use the gateway path. */
#include "LinGw.h"
#include "Dio.h"
#include "Dio_Cfg.h"
#include "LinIf.h"
#include "LinIf_Cfg.h"
#include "LinTp_Cfg.h"
#include "PduR_Cfg.h"

#define LINGW_CHANNEL 0u
#define LED_FLASH_CYCLES 10u /* 100 ms of LinGw_MainFunction */

volatile uint32_t linGwRequests; /* read by verify.py when the gateway does not answer */
static uint8_t ledCycles;

/* A request has been received completely from can3: send it to the slave and flash the LED. */
void LinTp_GwUserHookRxInd(PduIdType id, Std_ReturnType result) {
  if ((PDUR_LINGW_RX == id) && (E_OK == result)) {
    ++linGwRequests;
    (void)LinIf_ScheduleRequest(LINGW_CHANNEL, LINIF_SCHTBL_LIN1_UDS_REQ);
    Dio_WriteChannel(DIO_CHANNEL_LIN_LED, STD_HIGH);
    ledCycles = LED_FLASH_CYCLES;
  }
}

void LinGw_MainFunction(void) {
  if ((ledCycles > 0u) && (0u == --ledCycles)) {
    Dio_WriteChannel(DIO_CHANNEL_LIN_LED, STD_LOW);
  }
}

/* The last frame of the request is on its way: give the slave slots to respond. The switch happens
 * when the channel is idle, so this frame is still sent. UDS_RESP stays active until the next
 * request, which also covers a slave that answers with response-pending first. */
void LinTp_GwUserHookTxConfirm(PduIdType id, Std_ReturnType result) {
  (void)result;
  if (PDUR_LINGW_RX == id) {
    (void)LinIf_ScheduleRequest(LINGW_CHANNEL, LINIF_SCHTBL_LIN1_UDS_RESP);
  }
}
