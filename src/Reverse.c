#include "Reverse.h"
#include "Reverse_Cfg.h"
#include "PduR.h"
#include "PduR_Priv.h"
#include "PduR_Cfg.h"
#include <string.h>

static uint8_t payload[4095];
static enum { IDLE, RECEIVING, SENDING } state = IDLE;
static PduLengthType length, offset;
volatile uint32_t responseConfirmed, responseFailed;

BufReq_ReturnType Reverse_StartOfReception(PduIdType id, const PduInfoType *info,
                                           PduLengthType size, PduLengthType *space) {
    (void)info;
    if (id != REVERSE_Request_RX || state != IDLE || !size) return BUFREQ_E_NOT_OK;
    if (size > sizeof payload) return BUFREQ_E_OVFL;
    state = RECEIVING;
    offset = 0;
    length = size;
    *space = size;
    return BUFREQ_OK;
}
BufReq_ReturnType Reverse_CopyRxData(PduIdType id, const PduInfoType *info, PduLengthType *space) {
    if (id != REVERSE_Request_RX || state != RECEIVING || info->SduLength > length - offset)
        return BUFREQ_E_NOT_OK;
    memcpy(payload + offset, info->SduDataPtr, info->SduLength);
    offset += info->SduLength;
    *space = length - offset;
    return BUFREQ_OK;
}
void Reverse_TpRxIndication(PduIdType id, Std_ReturnType result) {
    if (id != REVERSE_Request_RX || state != RECEIVING) return;
    if (result != E_OK || offset != length) {
        state = IDLE;
        return;
    }
    for (unsigned i = 0; i < length / 2; ++i) {
        uint8_t tmp = payload[i];
        payload[i] = payload[length - 1 - i];
        payload[length - 1 - i] = tmp;
    }
    state = SENDING;
    offset = 0;
    PduInfoType info = {.SduDataPtr=payload, .SduLength=length};
    if (PduR_Transmit(PDUR_Response_TX, &info) != E_OK) {
        ++responseFailed;
        state = IDLE;
    }
}
BufReq_ReturnType Reverse_CopyTxData(PduIdType id, const PduInfoType *info,
                                    const RetryInfoType *retry, PduLengthType *remaining) {
    if (id != REVERSE_Response_TX || state != SENDING) return BUFREQ_E_NOT_OK;
    if (retry && retry->TpDataState == TP_DATARETRY) {
        if (retry->TxTpDataCnt > offset) return BUFREQ_E_NOT_OK;
        offset -= retry->TxTpDataCnt;
    }
    if (info->SduLength > length - offset) return BUFREQ_E_NOT_OK;
    memcpy(info->SduDataPtr, payload + offset, info->SduLength);
    offset += info->SduLength;
    *remaining = length - offset;
    return BUFREQ_OK;
}
void Reverse_TpTxConfirmation(PduIdType id, Std_ReturnType result) {
    if (id != REVERSE_Response_TX || state != SENDING) return;
    if (result == E_OK) ++responseConfirmed;
    else ++responseFailed;
    state = IDLE;
}
