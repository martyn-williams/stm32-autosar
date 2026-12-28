/* Application side of the UDS services configured in config/Dcm.json. */
#include "Dcm.h"
#include "Dcm_Priv.h"
#include "NvM.h"
#include "NvM_Cfg.h"
#include <string.h>

#define UDS_SW_VERSION "01.05.00"
#define UDS_SERIAL_SIZE sizeof(((SerialNumberType *)0)->value)
#define UDS_FLASH_BASE 0x08000000u

_Static_assert(sizeof(UDS_SW_VERSION) - 1u == 8u, "must match DID 0xF189 Size in config/Dcm.json");
_Static_assert(UDS_SERIAL_SIZE == 16u, "must match DID 0xF18C Size in config/Dcm.json");

extern SerialNumberType SerialNumber_Ram; /* NvM RAM mirror, loaded by NvM_ReadAll at boot */
extern uint32_t _data_load, _data, _edata; /* stm32.ld */

static uint8_t previousSerial[UDS_SERIAL_SIZE];
static uint32_t uploadRemaining;

Std_ReturnType Uds_GetSessionChangePermission(Dcm_SesCtrlType active, Dcm_SesCtrlType next,
                                              Dcm_NegativeResponseCodeType *nrc) {
  (void)active;
  (void)next;
  (void)nrc;
  return E_OK;
}

Std_ReturnType Uds_ReadSoftwareVersion(Dcm_OpStatusType op, uint8_t *data, uint16_t length,
                                       Dcm_NegativeResponseCodeType *nrc) {
  (void)op;
  (void)nrc;
  memcpy(data, UDS_SW_VERSION, length);
  return E_OK;
}

Std_ReturnType Uds_ReadSerialNumber(Dcm_OpStatusType op, uint8_t *data, uint16_t length,
                                    Dcm_NegativeResponseCodeType *nrc) {
  (void)op;
  (void)nrc;
  memcpy(data, SerialNumber_Ram.value, length);
  return E_OK;
}

/* The positive response is only sent once the block has reached NV memory. NvM takes the data from
 * its RAM mirror, so the previous value is kept to roll the mirror back if the write fails. */
Std_ReturnType Uds_WriteSerialNumber(Dcm_OpStatusType op, uint8_t *data, uint16_t length,
                                     Dcm_NegativeResponseCodeType *nrc) {
  NvM_RequestResultType result = NVM_REQ_NOT_OK;

  if (DCM_CANCEL == op) {
    return E_OK;
  }
  if (DCM_INITIAL == op) {
    for (uint16_t i = 0u; i < length; i++) {
      if ((data[i] < 0x20u) || (data[i] > 0x7Eu)) { /* printable ASCII only */
        *nrc = DCM_E_REQUEST_OUT_OF_RANGE;
        return E_NOT_OK;
      }
    }
    memcpy(previousSerial, SerialNumber_Ram.value, sizeof(previousSerial));
    memcpy(SerialNumber_Ram.value, data, length);
    if (E_OK == NvM_WriteBlock(NVM_BLOCKID_SerialNumber, NULL)) {
      return DCM_E_PENDING;
    }
  } else {
    (void)NvM_GetErrorStatus(NVM_BLOCKID_SerialNumber, &result);
    if (NVM_REQ_PENDING == result) {
      return DCM_E_PENDING;
    }
    if (NVM_REQ_OK == result) {
      return E_OK;
    }
  }
  memcpy(SerialNumber_Ram.value, previousSerial, sizeof(previousSerial));
  *nrc = DCM_E_GENERAL_PROGRAMMING_FAILURE;
  return E_NOT_OK;
}

/* Only the firmware image in internal flash can be uploaded; RAM and NV memory stay private. */
Std_ReturnType Uds_RequestUpload(Dcm_OpStatusType op, uint8_t format, uint8_t memoryId,
                                 uint32_t address, uint32_t size, uint32_t *blockLength,
                                 Dcm_NegativeResponseCodeType *nrc) {
  uint32_t imageEnd =
    (uint32_t)&_data_load + ((uint32_t)&_edata - (uint32_t)&_data); /* .data is stored last */
  (void)op;
  (void)memoryId;
  (void)blockLength;

  if ((0u != format) || (0u == size) || (address < UDS_FLASH_BASE) || (address >= imageEnd) ||
      (size > (imageEnd - address))) {
    *nrc = DCM_E_REQUEST_OUT_OF_RANGE;
    return E_NOT_OK;
  }
  uploadRemaining = size;
  return E_OK;
}

Dcm_ReturnReadMemoryType Uds_UploadRead(Dcm_OpStatusType op, uint8_t memoryId, uint32_t address,
                                        uint32_t size, Dcm_RequestDataArrayType data,
                                        Dcm_NegativeResponseCodeType *nrc) {
  (void)op;
  (void)memoryId;
  if (0u == size) { /* everything was already transferred */
    *nrc = DCM_E_REQUEST_SEQUENCE_ERROR;
    return DCM_READ_FAILED;
  }
  memcpy(data, (const void *)address, size);
  uploadRemaining -= size;
  return DCM_READ_OK;
}

Std_ReturnType Uds_RequestTransferExit(Dcm_OpStatusType op, Dcm_NegativeResponseCodeType *nrc) {
  (void)op;
  if (0u != uploadRemaining) {
    *nrc = DCM_E_REQUEST_SEQUENCE_ERROR;
    return E_NOT_OK;
  }
  return E_OK;
}
