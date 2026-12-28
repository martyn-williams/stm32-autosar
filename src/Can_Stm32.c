#include "Can.h"
#include "CanIf_Can.h"
#include "CanSM_CanIf.h"
#include <string.h>
#include "Can_IOCommon.h"

/* Renode only: the STM32F407 has two controllers. The third one is added by sim.resc at the address
 * CAN3 has on the STM32F413, with the same register layout as CAN1. */
#define CAN_CONTROLLERS 3u
#define CAN3_BASE 0x40003400u
#define CAN3_REGS(type, can1Regs) \
    ((volatile type *)(CAN3_BASE + ((uintptr_t)(can1Regs) - (uintptr_t)CAN1_CtrlSts)))

static volatile Can_CtrlNSts *ctrl[CAN_CONTROLLERS];
static volatile Can_TxMbx *tx[CAN_CONTROLLERS];
static volatile Can_RxMbx *rx[CAN_CONTROLLERS];
volatile uint32_t canRxFrames[CAN_CONTROLLERS]; /* read by verify.py when the gateway does not answer */
static Can_ControllerStateType mode[CAN_CONTROLLERS];
static PduIdType handle[CAN_CONTROLLERS];
static bool pending[CAN_CONTROLLERS];

void Can_Init(const Can_ConfigType *config) {
    (void)config;
    ctrl[0] = CAN1_CtrlSts; ctrl[1] = CAN2_CtrlSts; ctrl[2] = CAN3_REGS(Can_CtrlNSts, CAN1_CtrlSts);
    tx[0] = CAN1_TxMbx0; tx[1] = CAN2_TxMbx0; tx[2] = CAN3_REGS(Can_TxMbx, CAN1_TxMbx0);
    rx[0] = CAN1_RxMbx0; rx[1] = CAN2_RxMbx0; rx[2] = CAN3_REGS(Can_RxMbx, CAN1_RxMbx0);
    *(volatile uint32_t *)0x40023840 |= 3u << 25;
    for (unsigned i=0; i<CAN_CONTROLLERS; ++i) {
        ctrl[i]->ulMCReg.val = 1;
        while (!(ctrl[i]->ulMSReg.val & 1)) {}
        ctrl[i]->ulBTReg.val = (12u << 16) | (1u << 20) | 1u;
        mode[i] = CAN_CS_STOPPED;
    }
    volatile Can_Filter *f = CAN_ReceiveRule;
    f->ulFMReg.val = (14u << 8) | 1;
    /* CAN1 banks: 0 = Reverse request, 1 = UDS physical, 2 = UDS functional. CAN2: bank 14. */
    f->ulFS1Reg = 7u | (1u << 14);
    f->ulFReg[0][0] = 0x701u << 21;
    f->ulFReg[1][0] = 0x7E0u << 21;
    f->ulFReg[2][0] = 0x7DFu << 21;
    f->ulFReg[14][0] = (0x809u << 3) | 4u;
    f->ulFReg[0][1] = f->ulFReg[1][1] = f->ulFReg[2][1] = f->ulFReg[14][1] = 0xfffffffe;
    f->ulFA1Reg = 7u | (1u << 14);
    f->ulFMReg.val = 14u << 8;
    /* CAN3 has filter banks of its own; banks below the start bank in FMR belong to the controller. */
    f = CAN3_REGS(Can_Filter, CAN_ReceiveRule);
    f->ulFMReg.val = (14u << 8) | 1;
    f->ulFS1Reg = 1u;
    f->ulFReg[0][0] = 0x501u << 21;
    f->ulFReg[0][1] = 0xfffffffe;
    f->ulFA1Reg = 1u;
    f->ulFMReg.val = 14u << 8;
}
Std_ReturnType Can_SetControllerMode(uint8_t i, Can_ControllerStateType next) {
    if (i >= CAN_CONTROLLERS || (next != CAN_CS_STARTED && next != CAN_CS_STOPPED && next != CAN_CS_SLEEP)) return E_NOT_OK;
    ctrl[i]->ulMCReg.val = next == CAN_CS_STARTED ? 0u : next == CAN_CS_STOPPED ? 1u : 2u;
    while ((ctrl[i]->ulMSReg.val & 1u) != (next == CAN_CS_STOPPED)) {}
    mode[i] = next;
    CanIf_ControllerModeIndication(i, next);
    return E_OK;
}
Std_ReturnType Can_GetControllerMode(uint8_t i, Can_ControllerStateType *result) {
    if (i >= CAN_CONTROLLERS || !result) return E_NOT_OK;
    *result = mode[i];
    return E_OK;
}
Std_ReturnType Can_Write(Can_HwHandleType i, const Can_PduType *p) {
    if (i >= CAN_CONTROLLERS || mode[i] != CAN_CS_STARTED || !p || p->length > 8) return E_NOT_OK;
    if (pending[i] || !(ctrl[i]->ulTSReg.val & (1u << 26))) return E_BUSY;
    uint32_t words[2] = {0};
    memcpy(words, p->sdu, p->length);
    handle[i] = p->swPduHandle;
    pending[i] = true;
    tx[i]->ulTXDATALReg.val = words[0];
    tx[i]->ulTXDATAHReg.val = words[1];
    tx[i]->ulTXDLCTSReg.val = p->length;
    tx[i]->ulTXIDRQReg.val = ((p->id & 0x80000000u) ? ((p->id << 3) | 4u) : (p->id << 21)) | 1;
    return E_OK;
}
void Can_MainFunction_Write(void) {
    for (unsigned i=0; i<CAN_CONTROLLERS; ++i) {
        uint32_t status = ctrl[i]->ulTSReg.val;
        if (pending[i] && (status & 1)) {
            ctrl[i]->ulTSReg.val = 1;
            pending[i] = false;
            if (status & 2) CanIf_TxConfirmation(handle[i]);
        }
    }
}
void Can_MainFunction_Read(void) {
    for (unsigned i=0; i<CAN_CONTROLLERS; ++i) {
        if (mode[i] != CAN_CS_STARTED || !(ctrl[i]->ulRF0Reg.val & 3)) continue;
        uint32_t reg = rx[i]->ulRXIDReg.val;
        uint32_t words[] = {rx[i]->ulRXDATALReg.val, rx[i]->ulRXDATAHReg.val};
        uint8_t size = rx[i]->ulRXDLCTSReg.val & 15;
        ctrl[i]->ulRF0Reg.val = 1u << 5;
        ++canRxFrames[i];
        if ((reg & 2) || size > 8) continue;
        Can_HwType hw = {.ControllerId=i, .Hoh=i,
                         .CanId=(reg & 4) ? ((reg >> 3) | 0x80000000u) : reg >> 21};
        PduInfoType info = {.SduLength=size, .SduDataPtr=(uint8_t *)words};
        CanIf_RxIndication(&hw, &info);
    }
}

void CanIf_ControllerModeIndication(uint8_t i, Can_ControllerStateType state) {
    if (i < CAN_CONTROLLERS) mode[i] = state;
#ifdef USE_CANSM
    CanSM_ControllerModeIndication(i, state);
#endif
}

Std_ReturnType CanIf_UserRxCallout(const Can_HwType *hw,const PduInfoType *pdu) {
    if (!pdu->SduLength) return E_NOT_OK;
    unsigned type = pdu->SduDataPtr[0] >> 4;
    if (hw->ControllerId == 0 && hw->CanId == 0x701 && type <= 2) return E_OK;
    if (hw->ControllerId == 0 && hw->CanId == 0x7E0 && type <= 3) return E_OK;
    if (hw->ControllerId == 0 && hw->CanId == 0x7DF && type == 0) return E_OK; /* functional: SF only */
    if (hw->ControllerId == 1 && hw->CanId == 0x80000809 && type == 3) return E_OK;
    if (hw->ControllerId == 2 && hw->CanId == 0x501 && type <= 3) return E_OK;
    return E_NOT_OK;
}
