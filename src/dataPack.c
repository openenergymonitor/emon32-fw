#include <inttypes.h>
#include <stdbool.h>
#include <string.h>

#include "dataPack.h"
#include "driver_SERCOM.h"
#include "emon32_assert.h"
#include "temperature.h"
#include "util.h"

#include "qfplib-m0-full.h"

enum StrIdx_ {
  STR_MSG    = 0,
  STR_V      = 1,
  STR_P      = 2,
  STR_E      = 3,
  STR_PULSE  = 4,
  STR_TEMP   = 5,
  STR_COLON  = 6,
  STR_CRLF   = 7,
  STR_DQUOTE = 8,
  STR_LCURL  = 9,
  STR_RCURL  = 10,
  STR_COMMA  = 11,
  STR_ANALOG = 12,
  STR_PF     = 13,
  STR_I      = 14,
  STR_AP     = 15,
  STR_FREQ   = 16,
  STR_HUM    = 17,
  STR_CO2    = 18,
  STR_EMONTH = 19,
  STR_BATT   = 20,
  STR_EMONTX = 21
};

#define CONV_STR_W 21

/* "Fat" string with current length and buffer size. */
typedef struct StrN {
  char  *str; /* Pointer to the string */
  size_t n;   /* Length of the string  */
  size_t m;   /* Buffer length */
} StrN_t;

static void   catId(StrN_t *strD, uint32_t id, int32_t field, bool json);
static void   catMsg(StrN_t *strD, uint32_t msg, bool json);
static void   catTHId(StrN_t *strD, uint8_t id, uint8_t emonth, bool json);
static void   catTx(StrN_t *strD, const DataPackOpts_t *pOpts);
static void   initFields(StrN_t *pD, char *pS, const size_t m);
static size_t strnCat(StrN_t *strD, const StrN_t *strS);
static size_t strnCatFloat(StrN_t *strD, float v);
static size_t strnCatFromTmp(StrN_t *strD, const size_t len);
static size_t strnCatInt(StrN_t *strD, int32_t v);
static size_t strnCatUint(StrN_t *strD, uint32_t v);

static char tmpStr[CONV_STR_W] = {0};

/* Strings that are inserted in the transmitted message */
const StrN_t baseStr[(CONV_STR_W + 1u)] = {
    {.str = "MSG", .n = 3, .m = 4},    {.str = "V", .n = 1, .m = 2},
    {.str = "P", .n = 1, .m = 2},      {.str = "E", .n = 1, .m = 2},
    {.str = "pulse", .n = 5, .m = 6},  {.str = "t", .n = 1, .m = 2},
    {.str = ":", .n = 1, .m = 2},      {.str = "\r\n", .n = 2, .m = 3},
    {.str = "\"", .n = 1, .m = 2},     {.str = "{", .n = 1, .m = 2},
    {.str = "}", .n = 1, .m = 2},      {.str = ",", .n = 1, .m = 2},
    {.str = "analog", .n = 6, .m = 7}, {.str = "PF", .n = 2, .m = 3},
    {.str = "I", .n = 1, .m = 2},      {.str = "AP", .n = 2, .m = 3},
    {.str = "F", .n = 1, .m = 2},      {.str = "humidity", .n = 8, .m = 9},
    {.str = "co2", .n = 3, .m = 4},    {.str = "emonTH", .n = 6, .m = 7},
    {.str = "batt", .n = 4, .m = 5},   {.str = "emonTx", .n = 6, .m = 7}};

/*! @brief Append "<field><id>:" to the string
 *  @param [out] strD : pointer to the fat string
 *  @param [in] id : numeric index; don't print if >4095
 *  @param [in] field : field name index, e.g. "STR_V"
 *  @param [in] json : select format
 */
static void catId(StrN_t *strD, const uint32_t id, const int32_t field,
                  const bool json) {
  strD->n += strnCat(strD, &baseStr[STR_COMMA]);
  if (json) {
    strD->n += strnCat(strD, &baseStr[STR_DQUOTE]);
  }
  strD->n += strnCat(strD, &baseStr[field]);
  if (id < 4096) {
    strD->n += strnCatUint(strD, id);
  }
  if (json) {
    strD->n += strnCat(strD, &baseStr[STR_DQUOTE]);
  }
  strD->n += strnCat(strD, &baseStr[STR_COLON]);
}

/*! @brief Append the MSG field to the fat string
 *  @param [out] strD : pointer to the destination fat string
 *  @param [in] msg : message number
 *  @param [in] json : select format
 */
static void catMsg(StrN_t *strD, const uint32_t msg, const bool json) {
  /* <">MSG<">:<"><#><"> */

  if (json) {
    strD->n += strnCat(strD, &baseStr[STR_DQUOTE]);
  }
  strD->n += strnCat(strD, &baseStr[STR_MSG]);
  if (json) {
    strD->n += strnCat(strD, &baseStr[STR_DQUOTE]);
  }
  strD->n += strnCat(strD, &baseStr[STR_COLON]);
  strD->n += strnCatUint(strD, msg);
}

static void catTHId(StrN_t *strD, uint8_t id, uint8_t emonth, bool json) {
  /* <{">emonTH<emonth><">:<id> */
  if (json) {
    strD->n += strnCat(strD, &baseStr[STR_LCURL]);
    strD->n += strnCat(strD, &baseStr[STR_DQUOTE]);
  }
  strD->n += strnCat(strD, &baseStr[STR_EMONTH]);
  strD->n += strnCatUint(strD, emonth);
  if (json) {
    strD->n += strnCat(strD, &baseStr[STR_DQUOTE]);
  }
  strD->n += strnCat(strD, &baseStr[STR_COLON]);
  strD->n += strnCatUint(strD, id);
}

static void catTx(StrN_t *strD, const DataPackOpts_t *pOpts) {
  /* Opens the serial field for emonTx/Pi3 reporting. If from an RF source this
   * also includes the node ID; if not, just the opening brace if JSON.
   */
  if (pOpts->json) {
    strD->n += strnCat(strD, &baseStr[STR_LCURL]);
  }
  if (pOpts->fromRF) {
    if (pOpts->json) {
      strD->n += strnCat(strD, &baseStr[STR_DQUOTE]);
    }
    strD->n += strnCat(strD, &baseStr[STR_EMONTX]);
    if (pOpts->json) {
      strD->n += strnCat(strD, &baseStr[STR_DQUOTE]);
    }
    strD->n += strnCat(strD, &baseStr[STR_COLON]);
    strD->n += strnCatUint(strD, pOpts->nodeID);
    strD->n += strnCat(strD, &baseStr[STR_COMMA]);
  }
}

/*! @brief Initialise a fat string
 *  @param [out] pD : pointer to fat string
 *  @param [in] pS : pointer to string buffer
 *  @param [in] m : maximum width of the string
 */
static void initFields(StrN_t *pD, char *pS, const size_t m) {
  pD->str = pS;
  pD->n   = 0;
  pD->m   = m;
  memset(pD->str, 0, m);
}

/*! @brief Copy from tmpStr to fat string with bounds checking
 *  @param [out] strD : pointer to destination fat string
 *  @param [in] len : length of string in tmpStr (excluding null)
 *  @return number of characters copied
 */
static size_t strnCatFromTmp(StrN_t *strD, const size_t len) {
  if (strD->n >= strD->m) {
    return 0;
  }

  const size_t space  = strD->m - strD->n;
  const size_t toCopy = (len < space) ? len : space - 1u;

  memcpy(strD->str + strD->n, tmpStr, toCopy);
  strD->str[strD->n + toCopy] = '\0';
  return toCopy;
}

static size_t strnCatFloat(StrN_t *strD, const float v) {
  return strnCatFromTmp(strD, utilFtoa(tmpStr, v) - 1u);
}

static size_t strnCatInt(StrN_t *strD, const int32_t v) {
  return strnCatFromTmp(strD, utilItoa(tmpStr, v, ITOA_BASE10) - 1u);
}

static size_t strnCatUint(StrN_t *strD, const uint32_t v) {
  return strnCatFromTmp(strD, utilUtoa(tmpStr, v, ITOA_BASE10) - 1u);
}

/*! @brief Concatenate two fat strings
 *  @param [out] strD : pointer to destination string
 *  @param [in] strS : pointer to string to concatenate onto strD
 *  @return number of characters concatenated
 */
static size_t strnCat(StrN_t *strD, const StrN_t *strS) {
  /* Check bounds to make sure it won't go over the end. If so, return the
   * actual number of bytes that are copied.
   */
  if (strD->n >= strD->m) {
    return 0;
  }

  size_t newLen;
  size_t bytesToCopy;

  bytesToCopy = strS->n;
  newLen      = strS->n + strD->n;
  if (newLen >= strD->m) {
    bytesToCopy = strD->m - strD->n - 1u;
  }

  memcpy((strD->str + strD->n), strS->str, bytesToCopy);
  strD->str[strD->n + bytesToCopy] = '\0';
  return bytesToCopy;
}

size_t dataPackSerial(const Emon32Dataset_t *pData, char *pDst,
                      const DataPackOpts_t *pOpts) {
  EMON32_ASSERT(pData);
  EMON32_ASSERT(pDst);

  StrN_t strn;
  initFields(&strn, pDst, pOpts->bufSize);

  catTx(&strn, pOpts);
  catMsg(&strn, pData->msgNum, pOpts->json);

  /* V channels; only print V2/V3 if either active */
  const uint32_t numV = (pData->pECM->activeCh & 0x6) ? NUM_V : 1;

  for (size_t i = 0; i < numV; i++) {
    if (pOpts->json && !pOpts->pChsActive->V[i]) {
      continue;
    }
    catId(&strn, (i + 1), STR_V, pOpts->json);
    strn.n += strnCatFloat(&strn, pData->pECM->rmsV[i]);
  }

  /* Print frequency for V1 only */
  catId(&strn, 4096u, STR_FREQ, pOpts->json);
  strn.n += strnCatFloat(&strn, pData->pECM->freqV);

  /* CT channels (power, energy, [current, PF, apparent power])
   * Only print onboard CTs 7-12 if any are present
   */
  const uint32_t numCT =
      (pData->pECM->activeCh & (0x3f << (NUM_V + (NUM_CT / 2)))) ? NUM_CT
                                                                 : (NUM_CT / 2);

  for (size_t i = 0; i < numCT; i++) {
    if (pOpts->json && !pOpts->pChsActive->CT[i]) {
      continue;
    }
    catId(&strn, (i + 1), STR_P, pOpts->json);
    strn.n += strnCatInt(&strn, pData->pECM->CT[i].realPower);
  }
  for (size_t i = 0; i < numCT; i++) {
    if (pOpts->json && !pOpts->pChsActive->CT[i]) {
      continue;
    }
    catId(&strn, (i + 1), STR_E, pOpts->json);
    strn.n += strnCatInt(&strn, pData->pECM->CT[i].wattHour);
  }

  /* Verbose serial output */
  if (2u == pOpts->serialLogLevel) {
    for (size_t i = 0; i < numCT; i++) {
      if (pOpts->json && !pOpts->pChsActive->CT[i]) {
        continue;
      }
      catId(&strn, (i + 1), STR_I, pOpts->json);
      strn.n += strnCatFloat(&strn, pData->pECM->CT[i].rmsI);
    }
    for (size_t i = 0; i < numCT; i++) {
      if (pOpts->json && !pOpts->pChsActive->CT[i]) {
        continue;
      }
      catId(&strn, (i + 1), STR_PF, pOpts->json);
      strn.n += strnCatFloat(&strn, pData->pECM->CT[i].pf);
    }
    for (size_t i = 0; i < numCT; i++) {
      if (pOpts->json && !pOpts->pChsActive->CT[i]) {
        continue;
      }
      catId(&strn, (i + 1), STR_AP, pOpts->json);
      strn.n += strnCatInt(&strn, pData->pECM->CT[i].apparentPower);
    }
  }

  if ((!pOpts->json || pOpts->pChsActive->analog)) {
    catId(&strn, 3u, STR_ANALOG, pOpts->json);
    strn.n += strnCatUint(&strn, pData->pECM->ain);
  }

  /* When functioning as emonPi, don't send 1Wire/Pulse values as these are
   * handled by the attached SBC. */
  if (sercomExtIntfEnabled()) {
    for (size_t i = 0; i < NUM_OPA; i++) {
      if (pOpts->json && !pOpts->pChsActive->pulse[i]) {
        continue;
      }
      catId(&strn, (i + 1), STR_PULSE, pOpts->json);
      strn.n += strnCatUint(&strn, pData->pulseCnt[i]);
    }

    for (size_t i = 0; i < TEMP_MAX_ONEWIRE; i++) {
      if (pOpts->json && (pData->temp[i] == 4800)) {
        continue;
      }
      catId(&strn, (i + 1), STR_TEMP, pOpts->json);
      strn.n +=
          strnCatFloat(&strn, tempAsFloat(TEMP_INTF_ONEWIRE, pData->temp[i]));
    }
  }

  /* Terminate with } for JSON and \r\n */
  if (pOpts->json) {
    strn.n += strnCat(&strn, &baseStr[STR_RCURL]);
  }
  strn.n += strnCat(&strn, &baseStr[STR_CRLF]);
  return strn.n;
}

size_t dataPackSerialRF(const RFMRxPkt_t *pData, char *pDst,
                        const DataPackOpts_t *pOpts) {

  StrN_t strn;
  initFields(&strn, pDst, pOpts->bufSize);

  /* Decode emonTHx and emonTx6 depending on packet length */
  if (pData->dataLen < 20u) {

    /* Only handle known THx packet sizes. */
    if ((pData->dataLen != 12u) && (pData->dataLen != 14u)) {
      return 0;
    }

    const EmonTHReadings_t *readings = (EmonTHReadings_t *)pData->rxData;

    uint8_t vTh = (pData->dataLen == 12) ? 2u : 3u;
    float   tmp = 0.0f;

    catTHId(&strn, pData->senderID, vTh, pOpts->json);

    /* Temperatures; internal is 10x, external is 100x */
    catId(&strn, 0, STR_TEMP, pOpts->json);
    tmp = qfp_fdiv(qfp_int2float(readings->iTemp), 10.0f);
    strn.n += strnCatFloat(&strn, tmp);
    catId(&strn, 1, STR_TEMP, pOpts->json);
    tmp = qfp_fdiv(qfp_int2float(readings->eTemp), 100.0f);
    strn.n += strnCatFloat(&strn, tmp);

    /* Humidity is 10x */
    catId(&strn, 4096, STR_HUM, pOpts->json);
    tmp = qfp_fdiv(qfp_uint2float(readings->iHumidity), 10.0f);
    strn.n += strnCatFloat(&strn, tmp);

    /* Battery is 100x */
    catId(&strn, 4096, STR_BATT, pOpts->json);
    tmp = qfp_fdiv(qfp_uint2float(readings->batt), 100.0f);
    strn.n += strnCatFloat(&strn, tmp);

    /* Pulse */
    catId(&strn, 4096, STR_PULSE, pOpts->json);
    strn.n += strnCatUint(&strn, readings->pulse);

    /* CO2 (emonTH3 only) */
    if (vTh == 3u) {
      catId(&strn, 4096, STR_CO2, pOpts->json);
      strn.n += strnCatUint(&strn, readings->co2);
    }

    /* Terminate with } for JSON and \r\n */
    if (pOpts->json) {
      strn.n += strnCat(&strn, &baseStr[STR_RCURL]);
    }
    strn.n += strnCat(&strn, &baseStr[STR_CRLF]);
  } else {
    /* Only handle known packet sizes */
    if ((pData->dataLen != sizeof(PackedDataCT_t)) &&
        (pData->dataLen != sizeof(PackedDataTempPulse_t))) {
      return 0;
    }

    const PackedDataCT_t        *pCt = (PackedDataCT_t *)pData->rxData;
    const PackedDataTempPulse_t *pTP = (PackedDataTempPulse_t *)pData->rxData;

    const bool isCT = pData->dataLen == sizeof(PackedDataCT_t);

    catTx(&strn, pOpts);
    catMsg(&strn, (isCT ? pCt->msg : pTP->msg), pOpts->json);

    if (isCT) {

      for (size_t i = 0; i < NUM_V; i++) {
        catId(&strn, i + 1u, STR_V, pOpts->json);
        strn.n +=
            strnCatFloat(&strn, qfp_fdiv(qfp_uint2float(pCt->V[i]), 100.0f));
      }

      for (size_t i = 0; i < (NUM_CT / 2); i++) {
        catId(&strn, i + 1u, STR_P, pOpts->json);
        strn.n += strnCatInt(&strn, pCt->P[i]);
      }

      for (size_t i = 0; i < (NUM_CT / 2); i++) {
        catId(&strn, i + 1u, STR_E, pOpts->json);
        strn.n += strnCatInt(&strn, pCt->E[i]);
      }

    } else {

      catId(&strn, 3u, STR_ANALOG, pOpts->json);
      strn.n += strnCatUint(&strn, pTP->analog[0]);

      for (size_t i = 0; i < NUM_OPA; i++) {
        catId(&strn, i + 1u, STR_PULSE, pOpts->json);
        strn.n += strnCatUint(&strn, pTP->pulse[i]);
      }

      for (size_t i = 0; i < TEMP_MAX_ONEWIRE; i++) {
        if (pOpts->json && (pTP->temp[i] == 30000)) {
          continue;
        }

        catId(&strn, i + 1u, STR_TEMP, pOpts->json);
        strn.n +=
            strnCatFloat(&strn, qfp_fdiv(qfp_int2float(pTP->temp[i]), 100.0f));
      }
    }

    if (pOpts->json) {
      strn.n += strnCat(&strn, &baseStr[STR_RCURL]);
    }
    strn.n += strnCat(&strn, &baseStr[STR_CRLF]);
  }
  return strn.n;
}

uint8_t dataPackPacked(const Emon32Dataset_t *pData, void *pPacked,
                       const PackedRange_t range) {

  if (PACKED_TEMP_PULSE == range) {
    PackedDataTempPulse_t *pP = (PackedDataTempPulse_t *)pPacked;
    pP->msg                   = pData->msgNum;
    for (size_t t = 0; t < TEMP_MAX_ONEWIRE; t++) {
      pP->temp[t] = (int16_t)((pData->temp[t] * 6) + (pData->temp[t] >> 2));
    }

    for (size_t p = 0; p < NUM_OPA; p++) {
      pP->pulse[p] = pData->pulseCnt[p];
    }

    pP->analog[0] = pData->pECM->ain;

    return sizeof(*pP);
  } else {
    PackedDataCT_t *pP = (PackedDataCT_t *)pPacked;
    pP->msg            = pData->msgNum;
    for (size_t v = 0; v < NUM_V; v++) {
      pP->V[v] =
          (uint16_t)qfp_float2int_z(qfp_fmul(pData->pECM->rmsV[v], 100.0f));
    }

    const size_t isCT7_12 = (size_t)(PACKED_CT7_12 == range);
    for (size_t i = 0; i < (NUM_CT / 2); i++) {
      pP->P[i] =
          (int16_t)pData->pECM->CT[i + ((NUM_CT / 2) * isCT7_12)].realPower;
      pP->E[i] = pData->pECM->CT[i + ((NUM_CT / 2) * isCT7_12)].wattHour;
    }
    return sizeof(*pP);
  }
}
