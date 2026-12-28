#pragma once
#include "ComStack_Types.h"
BufReq_ReturnType Reverse_StartOfReception(PduIdType, const PduInfoType *, PduLengthType, PduLengthType *);
BufReq_ReturnType Reverse_CopyRxData(PduIdType, const PduInfoType *, PduLengthType *);
void Reverse_TpRxIndication(PduIdType, Std_ReturnType);
BufReq_ReturnType Reverse_CopyTxData(PduIdType, const PduInfoType *, const RetryInfoType *, PduLengthType *);
void Reverse_TpTxConfirmation(PduIdType, Std_ReturnType);
