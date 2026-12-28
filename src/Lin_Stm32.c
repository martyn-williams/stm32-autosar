/* LIN master driver on USART2, polled from the EcuM fast loop. Tested on Renode only: its UART has no
 * break generation or LIN mode, and it does not echo transmitted bytes as a LIN transceiver does. */
#include "Lin.h"
#include "Lin_Priv.h"
#include "LinIf.h"
#include "FreeRTOS.h"
#include "task.h"
#include <string.h>

#define USART2_BASE 0x40004400u
#define USART_SR (*(volatile uint32_t *)(USART2_BASE + 0x00u))
#define USART_DR (*(volatile uint32_t *)(USART2_BASE + 0x04u))
#define USART_BRR (*(volatile uint32_t *)(USART2_BASE + 0x08u))
#define USART_CR1 (*(volatile uint32_t *)(USART2_BASE + 0x0Cu))
#define USART_CR2 (*(volatile uint32_t *)(USART2_BASE + 0x10u))
#define RCC_APB1ENR (*(volatile uint32_t *)0x40023840u)
#define SR_RXNE (1u << 5)
#define SR_TXE (1u << 7)
#define CR1_SBK (1u << 0)
#define CR1_RE (1u << 2)
#define CR1_TE (1u << 3)
#define CR1_UE (1u << 13)
#define CR2_LINEN (1u << 14)
#define LIN_SYNC 0x55u
#define LIN_APB1_HZ 42000000u
#define LIN_BAUDRATE 19200u
/* Longest frame plus the 40% tolerance of the LIN specification, and shorter than the 20 ms slots of
 * config/LinIf.json so that LinIf is idle again when the next slot starts. */
#define LIN_RESPONSE_TIMEOUT_TICKS pdMS_TO_TICKS(15)

static Lin_ChannelContextType context;
static const Lin_ChannelConfigType channels[] = {
  {.context = &context, .baudrate = LIN_BAUDRATE, .hwInstanceId = 0},
};
const Lin_ConfigType Lin_Config = {.channelConfigs = channels, .numOfChannels = ARRAY_SIZE(channels)};

static uint8_t txBytes[2u + 8u + 1u]; /* sync, PID, data, checksum */
static uint8_t txLength, txIndex;
uint8_t linRxBytes[8u + 1u]; /* global, and the counters below, for the diagnosis in verify.py */
static uint8_t rxLength, rxIndex;
static uint8_t pidForChecksum;
static boolean enhancedChecksum;
static TickType_t rxStart;
static Lin_StatusType status = LIN_OPERATIONAL;
volatile uint32_t linFramesStarted, linRxByteCount, linRxOk, linRxBad, linRxTimeouts;

static uint8_t Checksum(const uint8_t *data, uint8_t length) {
  uint16_t sum = enhancedChecksum ? pidForChecksum : 0u;
  for (uint8_t i = 0u; i < length; i++) {
    sum += data[i];
    if (sum > 0xFFu) {
      sum -= 0xFFu;
    }
  }
  return (uint8_t)~sum;
}

Std_ReturnType LinAc_Init(uint8_t controller, const Lin_ChannelConfigType *config) {
  (void)controller;
  RCC_APB1ENR |= 1u << 17;
  USART_BRR = LIN_APB1_HZ / config->baudrate;
  USART_CR2 = CR2_LINEN;
  USART_CR1 = CR1_UE | CR1_TE | CR1_RE;
  return E_OK;
}

Std_ReturnType LinAc_SetSleepMode(uint8_t controller, const Lin_ChannelConfigType *config) {
  (void)controller;
  (void)config;
  USART_CR1 = 0u;
  status = LIN_CH_SLEEP;
  return E_OK;
}

Std_ReturnType Lin_SendFrame(uint8_t channel, const Lin_PduType *pdu) {
  if ((channel >= ARRAY_SIZE(channels)) || (LIN_CS_STARTED != context.state) || (pdu->Dl > 8u)) {
    return E_NOT_OK;
  }
  while (0u != (USART_SR & SR_RXNE)) {
    (void)USART_DR; /* a late response of the previous frame */
  }
  pidForChecksum = (uint8_t)pdu->Pid;
  enhancedChecksum = (LIN_ENHANCED_CS == pdu->Cs);
  txBytes[0] = LIN_SYNC;
  txBytes[1] = (uint8_t)pdu->Pid;
  txLength = 2u;
  txIndex = 0u;
  rxIndex = 0u;
  if (LIN_FRAMERESPONSE_TX == pdu->Drc) {
    memcpy(&txBytes[2], pdu->SduPtr, pdu->Dl);
    txBytes[2u + pdu->Dl] = Checksum(pdu->SduPtr, pdu->Dl);
    txLength += pdu->Dl + 1u;
    rxLength = 0u;
    status = LIN_TX_BUSY;
  } else {
    rxLength = pdu->Dl + 1u;
    rxStart = xTaskGetTickCount();
    status = LIN_RX_BUSY;
  }
  USART_CR1 |= CR1_SBK;
  ++linFramesStarted;
  return E_OK;
}

Lin_StatusType Lin_GetStatus(uint8_t channel, uint8_t **sdu) {
  (void)channel;
  if (LIN_RX_OK == status) {
    *sdu = linRxBytes;
  }
  return status;
}

void Lin_MainFunction(void) {
  while ((txIndex < txLength) && (0u != (USART_SR & SR_TXE))) {
    USART_DR = txBytes[txIndex++];
  }
  if ((LIN_TX_BUSY == status) && (txIndex == txLength)) {
    status = LIN_TX_OK;
  }
}

void Lin_MainFunction_Read(void) {
  if (LIN_RX_BUSY != status) {
    return;
  }
  while ((rxIndex < rxLength) && (0u != (USART_SR & SR_RXNE))) {
    linRxBytes[rxIndex++] = (uint8_t)USART_DR;
    ++linRxByteCount;
  }
  if (rxIndex == rxLength) {
    status = (Checksum(linRxBytes, rxLength - 1u) == linRxBytes[rxLength - 1u]) ? LIN_RX_OK : LIN_RX_ERROR;
    if (LIN_RX_OK == status) {
      ++linRxOk;
    } else {
      ++linRxBad;
    }
  } else if ((xTaskGetTickCount() - rxStart) >= LIN_RESPONSE_TIMEOUT_TICKS) {
    status = LIN_RX_NO_RESPONSE;
    ++linRxTimeouts;
  }
}
