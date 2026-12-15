#include <stdbool.h>
#include <string.h>

#ifndef HOSTED

#include "asm_math.h"
#include "qfplib-m0-full.h"

#else

#include <assert.h>
#include <math.h>
#include <stdio.h>
#include <stdlib.h>

#include "emonCM_test.h"

#endif /* HOSTED */

#include "emon_CM.h"
#include "emon_CM_coeffs.h"

#define PROC_DEPTH   16u /* Voltage sample buffer depth. Must be power of 2. */
#define ZC_HYST      2   /* Zero crossing hysteresis */
#define ZC_HYST_AV   8 /* Zero crossing hysteresis when using assumd voltage */
#define EQUIL_CYCLES 8 /* Number of cycles to discard at startup */
#define ZC_MIN_VPEAK                                                           \
  40 /* Minimum peak voltage to accept zero-crossings (40 counts = ~14V mains) \
      */
#define ZC_PERIOD_MIN_US                                                       \
  14000 /* Minimum period between crossings (14ms = ~71Hz, 60Hz +13.5%         \
           tolerance) */
#define ZC_PERIOD_MAX_US                                                       \
  25000 /* Maximum period between crossings (25ms = 40Hz) */

_Static_assert(!(PROC_DEPTH & (PROC_DEPTH - 1)),
               "PROC_DEPTH is not a power of 2.");

static const float TWO_PI = (6.2831853072f);

static bool channelActive[VCT_TOTAL] = {0};
static bool threePhase               = false;
static bool useAssumedV              = false;

/*************************************
 * Local typedefs
 *************************************/

typedef enum Polarity_ { POL_POS, POL_NEG } Polarity_t;

typedef struct VAccumulator_ {
  uint64_t sumV_sqr;
  int32_t  sumV_deltas;
} VAccumulator_t;

typedef struct CTAccumulator_ {
  int64_t  sumPA[2];
  int64_t  sumPB[2];
  uint64_t sumI_sqr;
  int32_t  sumI_deltas;
} CTAccumulator_t;

typedef struct Accumulator_ {
  VAccumulator_t  processV[NUM_V * 2]; /* Additional space for 3-phase L-L */
  CTAccumulator_t processCT[NUM_CT];
  uint32_t        analog[NUM_AIN];
  uint32_t        numSamples;
  uint32_t        cycles;
  uint32_t        tStart_us;
  uint32_t        tDelta_us;
} Accumulator_t;

typedef struct CalcRMS_ {
  float    cal;
  uint64_t sSqr;
  int32_t  sDelta;
  uint32_t numSamples;
} CalcRMS_t;

typedef struct RawSampleSetUnpacked {
  q15_t smp[VCT_TOTAL + NUM_AIN];
} RawSampleSetUnpacked_t;

/*************************************
 * Function prototypes
 *************************************/

static inline q15_t __STRUNCATE(int32_t val) RAMFUNC;
static q15_t        applyCorrection(q15_t smp) RAMFUNC;
static float        calcRMS(const CalcRMS_t *pSrc) RAMFUNC;
static bool         zeroCrossingSW(q15_t smpV, uint32_t timeNow_us) RAMFUNC;

static void  accumSwapClear(void);
static float calibrationAmplitude(float cal, bool isV);
static void calibrationPhase(CTCfg_t *pCfgCT, const VCfg_t *pCfgV, size_t idxCT,
                             bool vChan2);
static void configChannelCT(size_t ch);
static void configChannelV(size_t ch);
static int32_t  floorf_(const float f);
static void     swapPtr(void **pIn1, void **pIn2);
static uint32_t UDivRound(const uint32_t n, const uint32_t d);

/******************************************************************************
 * Pre-processing
 *****************************************************************************/

static RawSampleSetUnpacked_t dspBuffer[DOWNSAMPLE_TAPS];

/******************************************************************************
 * Accumulators
 *****************************************************************************/

static Accumulator_t  accumBuffer[2];
static Accumulator_t *accumCollecting = accumBuffer;
static Accumulator_t *accumProcessing = accumBuffer + 1;

static ECMPerformance_t  perfCounter[2];
static ECMPerformance_t *perfActive = perfCounter;
static ECMPerformance_t *perfIdle   = perfCounter + 1;

static ECMDataset_t datasetProc = {0};

static uint32_t t_ZClast = 0;

/******** FIXED POINT MATHS FUNCTIONS ********
 *
 * Adapted from Arm CMSIS-DSP: https://github.com/ARM-software/CMSIS-DSP
 */

/*! @brief Truncate Q31 to a Q15 fixed point, round to nearest LSB
 *  @param [in] val value to truncate
 *  @return Q15 truncated val
 */
static RAMFUNC inline q15_t __STRUNCATE(int32_t val) {
  val += (1u << 15);
  return (q15_t)(val >> 15);
}

/***** END FIXED POINT FUNCIONS *****/

static RAMFUNC float calcRMS(const CalcRMS_t *pSrc) {
  const double numSamples = qfp_uint2double(pSrc->numSamples);
  const double meanSqr    = qfp_ddiv(qfp_uint642double(pSrc->sSqr), numSamples);
  const double mean       = qfp_ddiv(qfp_int2double(pSrc->sDelta), numSamples);
  double       rms        = qfp_dsub(meanSqr, qfp_dmul(mean, mean));

  if (rms < 0.0) {
    rms = 0.0;
  }
  rms = qfp_dsqrt(rms);
  rms = qfp_dmul(qfp_float2double(pSrc->cal), rms);

  return qfp_double2float(rms);
}

/*! @brief Swap pointers to buffers */
static void swapPtr(void **pIn1, void **pIn2) {
  void *tmp = *pIn1;
  *pIn1     = *pIn2;
  *pIn2     = tmp;
}

static uint32_t UDivRound(const uint32_t n, const uint32_t d) {
  /* Round with even biasing */
  uint32_t q = n / d;
  uint32_t r = n % d;

  /* fraction > 0.5 */
  const bool fgh = r > (d >> 1);
  /* fraction == 0.5 and ODD */
  const bool rho = (r == (d >> 1)) && (q & 1u) && !(d & 1u);
  if (fgh || rho) {
    q++;
  }
  return q;
}

/******************************************************************************
 * Configuration
 *****************************************************************************/

static ECMCfg_t ecmCfg           = {0};
static bool     processTrigger   = false;
static uint8_t  mapLogCT[NUM_CT] = {0};
static uint8_t  discardCycles    = EQUIL_CYCLES;
static bool     initDone         = false;

ECMCfg_t *ecmConfigGet(void) { return &ecmCfg; }

void ecmConfigChannel(const size_t ch) {
  if (ch < NUM_V) {
    configChannelV(ch);
    if ((NUM_V == 3u) && channelActive[1] && channelActive[2]) {
      threePhase = true;
    } else {
      threePhase = false;
    }
  } else {
    configChannelCT(ch - NUM_V);
  }
}

void configChannelCT(size_t ch) {
  channelActive[ch + NUM_V] = ecmCfg.ctCfg[ch].active;

  if (ecmCfg.ctCfg[ch].active) {
    datasetProc.activeCh |= 1u << (ch + NUM_V);
  } else {
    datasetProc.activeCh &= ~(1u << (ch + NUM_V));
  }

  ecmCfg.ctCfg[ch].ctCal =
      calibrationAmplitude(ecmCfg.ctCfg[ch].ctCalRaw, false);

  calibrationPhase(&ecmCfg.ctCfg[ch], ecmCfg.vCfg, ecmCfg.mapCTLog[ch], false);
  if (ecmCfg.ctCfg[ch].vChan1 != ecmCfg.ctCfg[ch].vChan2) {
    calibrationPhase(&ecmCfg.ctCfg[ch], ecmCfg.vCfg, ecmCfg.mapCTLog[ch], true);
  }
}

void configChannelV(size_t ch) {
  channelActive[ch] = ecmCfg.vCfg[ch].vActive;

  if (ecmCfg.vCfg[ch].vActive) {
    datasetProc.activeCh |= (1u << ch);
  } else {
    datasetProc.activeCh &= ~(1u << ch);
  }

  ecmCfg.vCfg[ch].voltageCal =
      calibrationAmplitude(ecmCfg.vCfg[ch].voltageCalRaw, true);
}

void ecmConfigInit(void) {

  /* Map the logical channel back to the CT to unwind the data */
  for (uint8_t i = 0; i < NUM_CT; i++) {
    mapLogCT[ecmCfg.mapCTLog[i]] = i;
  }

  for (size_t i = 0; i < NUM_V; i++) {
    configChannelV(i);
  }

  /* 3-phase if all present and active */
  if ((NUM_V == 3) && channelActive[1] && channelActive[2]) {
    threePhase = true;
  }

  /* Configure each CT channel and load the initial Wh value from NVM. */
  for (size_t i = 0; i < NUM_CT; i++) {
    configChannelCT(i);

    /* Only restore Wh accumulator at first init. */
    if (!initDone) {
      datasetProc.CT[i].wattHour = ecmCfg.ctCfg[i].wattHourInit;
    }
  }

  initDone = true;
}

void ecmConfigReportCycles(uint32_t reportCycles) {
  ecmCfg.reportCycles  = reportCycles;
  ecmCfg.reportTime_us = (1000000u / ecmCfg.mainsFreq) * reportCycles;
}

/******************************************************************************
 * Data acquisition
 *****************************************************************************/

static volatile RawSampleSetPacked_t adcSamples[SAMPLE_BUF_DEPTH];
static volatile RawSampleSetPacked_t *volatile adcActive = adcSamples;
static volatile RawSampleSetPacked_t *volatile adcProc   = adcSamples + 1;

static float residualEnergy[NUM_CT] = {0};

void ecmDataBufferSwap(void) {
  swapPtr((void **)&adcActive, (void **)&adcProc);
}

void ecmDataBuffer(volatile RawSampleSetPacked_t **p0,
                   volatile RawSampleSetPacked_t **p1) {
  *p0 = adcActive;
  *p1 = adcProc;
}

/******************************************************************************
 * Functions
 *****************************************************************************/

static RAMFUNC q15_t applyCorrection(q15_t smp) {
  smp = smp - (1u << (ADC_RES_BITS - 1u));
  if (ecmCfg.correction.valid) {
    int64_t prod = smul64(smp, ecmCfg.correction.gain);
    int32_t y    = (int32_t)((prod + (1LL << 19)) >> 20);

    if (y > 2047) {
      y = 2047;
    }
    if (y < -2048) {
      y = -2048;
    }

    return (q15_t)y;

  } else {
    return smp;
  }
}

static void accumSwapClear(void) {
  swapPtr((void **)&accumCollecting, (void **)&accumProcessing);
  (void)memset((void *)accumCollecting, 0, sizeof(*accumCollecting));
}

/*! @brief Zero crossing detection, software
 *  @param [in] smpV : current voltage sample
 *  @param [in] timeNow_us : current time in microseconds
 *  @return true for positive crossing, false otherwise
 */
RAMFUNC bool zeroCrossingSW(q15_t smpV, uint32_t timeNow_us) {
  static Polarity_t polarityLast     = POL_POS;
  static int8_t     hystCnt          = ZC_HYST;
  static q15_t      vPeakSinceLastZC = 0;
  static uint32_t   lastZC_us        = 0;
  Polarity_t        polarityNow      = (smpV < 0) ? POL_NEG : POL_POS;

  /* Track peak voltage magnitude since last zero-crossing */
  union {
    int   i;
    q15_t q;
  } abs;
  abs.i      = (smpV < 0) ? -smpV : smpV;
  q15_t absV = abs.q;
  if (absV > vPeakSinceLastZC) {
    vPeakSinceLastZC = absV;
  }

  if (polarityNow != polarityLast) {
    hystCnt--;
    if (0 == hystCnt) {
      hystCnt      = ZC_HYST;
      polarityLast = polarityNow;
      if (POL_POS == polarityNow) {
        /* Validate zero-crossing before accepting it:
         * 1. Must have seen sufficient voltage amplitude
         * 2. Period since last crossing must be reasonable
         */
        bool validAmplitude = (vPeakSinceLastZC >= ZC_MIN_VPEAK) || useAssumedV;
        bool validPeriod    = true;

        if (lastZC_us != 0 && timeNow_us != 0) {
          uint32_t period_us = timeNow_us - lastZC_us;
          /* Accept period if within reasonable bounds for 40-71 Hz */
          validPeriod        = (period_us >= ZC_PERIOD_MIN_US &&
                                period_us <= ZC_PERIOD_MAX_US) ||
                               useAssumedV;
        }

        if (validAmplitude && validPeriod) {
          lastZC_us        = timeNow_us;
          vPeakSinceLastZC = 0; /* Reset for next cycle */
          return true;
        }
        /* Invalid crossing - reset peak tracker anyway */
        vPeakSinceLastZC = 0;
      }
    }
  } else {
    hystCnt = useAssumedV ? ZC_HYST_AV : ZC_HYST;
  }
  return false;
}

/*! @brief Return the floor of a float
 *  @param [in] f : float in
 *  @return integer floor of f
 */
static int32_t floorf_(const float f) {
  int32_t i = qfp_float2int_z(f);
  if (qfp_int2float(i) > f) {
    i -= 1;
  }
  return i;
}

/*! @brief Turn an amplitude calibration value into a factor to change the
 *         abstract value into the real value, accounting for ADC width.
 *  @param [in] cal : the calibration value
 *  @param [in] isV : true for voltage, false for CT
 *  @return the scaled calibration value
 */
static float calibrationAmplitude(float cal, bool isV) {
  const float vCalRef  = (CAL_V * ADC_VREF) / (1 << ADC_RES_BITS);
  const float ctCalRef = (CAL_CT * ADC_VREF) / (1 << ADC_RES_BITS);

  if (isV) {
    return qfp_fmul(cal, vCalRef);
  } else {
    return qfp_fmul(cal, ctCalRef);
  }
}

/*! @brief Decompose a floating point CT phase into an X/Y pair for
 *         interpolation.
 *  @param [out] pCfgCT : pointer to CT configuration struct
 *  @param [in] pCfgV : to pointer to array of V configuration structs
 *  @param [in] idxCT : physical index (0-based) of the CT
 *  @param [in] vChan2 : true for the 2nd V channel for L-L loads
 */
static void calibrationPhase(CTCfg_t *pCfgCT, const VCfg_t *pCfgV, size_t idxCT,
                             bool vChan2) {

  size_t idxV  = !vChan2 ? pCfgCT->vChan1 : pCfgCT->vChan2;
  size_t idxPh = !vChan2 ? 0u : 1u;

  /* Compensate for V phase */
  float phiCT_V = qfp_fsub(pCfgCT->phCal, pCfgV[idxV].phase);

  /* Calculate phase change over full set
   *  - Sample rate, f_smp, in Hz: 1E6 / (t_s * OS_R * VCT)
   *  - Sample rate in °: 360 * f_mains / f_smp
   *  - Sample rate in rad: 2π / 360 * °
   *  => 2π / 1E6 * f_mains * t_s * OS_R * VCT (360s cancel)
   */
  const uint32_t samplePeriodus = ecmCfg.samplePeriod * OVERSAMPLING_RATIO;
  const uint32_t numSamples = ecmCfg.ainActive[0] ? VCT_TOTAL + 1u : VCT_TOTAL;
  const float    freq =
      pCfgCT->fMeasured ? datasetProc.freqV : qfp_uint2float(ecmCfg.mainsFreq);

  float phaseShift_deg =
      qfp_fmul((360.0f / 1E6f),
               qfp_fmul(qfp_uint2float(samplePeriodus * numSamples), freq));
  float phaseShiftSets = qfp_fdiv(phiCT_V, phaseShift_deg);

  /* After downsampling, the time between samples remains t_s _not_ 2*t_s.
   * Consider samples to be bunched in the first half of the full sample window.
   */
  float phaseShiftSmpIdx =
      qfp_fdiv(qfp_int2float((int32_t)(idxCT - idxV + NUM_V)),
               qfp_fmul(qfp_uint2float(numSamples), (float)OVERSAMPLING_RATIO));

  phaseShiftSets = qfp_fadd(phaseShiftSets, phaseShiftSmpIdx);

  const int32_t floorPhaseShiftSets = floorf_(phaseShiftSets);

  if (0 <= floorPhaseShiftSets) {
    pCfgCT->idxInterpolateCT = (uint32_t)(1 + floorPhaseShiftSets);
    pCfgCT->idxInterpolateV  = 0;
  } else {
    pCfgCT->idxInterpolateCT = 0;
    pCfgCT->idxInterpolateV  = (uint32_t)(-(1 + floorPhaseShiftSets));
  }

  phaseShiftSets = qfp_fsub(phaseShiftSets, qfp_int2float(floorPhaseShiftSets));
  pCfgCT->phaseY[idxPh] = phaseShiftSets;

  float sampleRate_rad = qfp_fmul(phaseShift_deg, (TWO_PI / 360.0f));
  float phaseShift_rad = qfp_fmul(phaseShiftSets, phaseShift_deg);
  phaseShift_rad       = qfp_fmul(phaseShift_rad, (TWO_PI / 360.0f));

  float shiftXRate =
      qfp_fsub(1.0f, qfp_fdiv(qfp_fmul(phaseShift_rad, phaseShift_rad), 2.0f));
  float rateSqr =
      qfp_fsub(1.0f, qfp_fdiv(qfp_fmul(sampleRate_rad, sampleRate_rad), 2.0f));
  pCfgCT->phaseX[idxPh] =
      qfp_fsub(shiftXRate, qfp_fmul(pCfgCT->phaseY[idxPh], rateSqr));
}

void ecmEnergyClear(void) {
  for (size_t i = 0; i < NUM_CT; i++) {
    datasetProc.CT[i].wattHour = 0;
    residualEnergy[i]          = 0.0f;
  }
}

void ecmEnergyClearChannel(const size_t idx) {
  if (idx < NUM_CT) {
    datasetProc.CT[idx].wattHour = 0;
    residualEnergy[idx]          = 0.0f;
  }
}

void ecmEnergySetChannel(const size_t idx, const int32_t wh) {
  if (idx < NUM_CT) {
    datasetProc.CT[idx].wattHour = wh;
    residualEnergy[idx]          = 0.0f;
  }
}

void ecmFlush(void) {
  discardCycles = EQUIL_CYCLES;
  t_ZClast      = 0;

  (void)memset(accumBuffer, 0, (2 * sizeof(*accumBuffer)));
  (void)memset(dspBuffer, 0, (DOWNSAMPLE_TAPS * sizeof(*dspBuffer)));
  (void)memset(&residualEnergy, 0, (sizeof(*residualEnergy) * NUM_CT));
}

RAMFUNC void ecmFilterSample(SampleSet_t *pDst) {
  /* The FIR half band filter is symmetric, so the coefficients are folded.
   * Alternating coefficients are 0, so are not included in any outputs.
   * For an ODD number of taps, the centre coefficent is handled
   * individually, then the other taps in a loop.
   *
   * b_0 | b_2 | .. | b_X | .. | b_2 | b_0
   *
   * For an EVEN number of taps, loop across all the coefficients:
   *
   * b_0 | b_2 | .. | b_2 | b_0
   */
  static uint8_t idxInj         = 0;
  const uint8_t  downsampleTaps = DOWNSAMPLE_TAPS;

  const uint32_t idxInjPrev =
      (0 == idxInj) ? (downsampleTaps - 1u) : (idxInj - 1u);

  /* Copy the packed raw ADC value into the unpacked buffer; samples[1] is
   * the most recent sample. Need to account for the analog scan as well, as
   * packing is contiguous regardless of whether it is active.
   */
  const size_t stride = ecmCfg.ainActive[0] ? (VCT_TOTAL + NUM_AIN) : VCT_TOTAL;
  const uint16_t *raw = (const uint16_t *)adcProc;

  for (size_t idxSmp = 0; idxSmp < stride; idxSmp++) {
    dspBuffer[idxInjPrev].smp[idxSmp] = applyCorrection(raw[idxSmp]);
    dspBuffer[idxInj].smp[idxSmp]     = applyCorrection(raw[stride + idxSmp]);
  }

  /* For an ODD number of taps, take the unique middle value to start. As
   * the filter is symmetric, this is the final element in the array.
   */
  const q15_t  coeffMid = firCoeffs[COEFF_UNIQUE_NUM - 1u];
  uint_fast8_t idxMid   = idxInj + (downsampleTaps / 2) + 1u;
  if (idxMid >= downsampleTaps)
    idxMid -= downsampleTaps;

  /* Loop over the FIR coefficients, sub loop through channels. The filter
   * is folded so the symmetric FIR coefficients are used for both samples.
   */
  uint_fast8_t idxSmp[COEFF_UNIQUE_NUM - 1][2];
  uint_fast8_t idxSmpStart = idxInj;
  uint_fast8_t idxSmpEnd =
      ((downsampleTaps - 1u) == idxInj) ? 0 : (idxInj + 1u);
  if (idxSmpEnd >= downsampleTaps)
    idxSmpEnd -= downsampleTaps;

  idxSmp[0][0] = idxSmpStart;
  idxSmp[0][1] = idxSmpEnd;

  /* Build a table of indices for the samples and coefficients. Converge
   * toward the middle, checking for over/underflow */
  for (size_t i = 1; i < (COEFF_UNIQUE_NUM - 1); i++) {
    idxSmpStart -= 2u;
    if (idxSmpStart > downsampleTaps)
      idxSmpStart += downsampleTaps;

    idxSmpEnd += 2u;
    if (idxSmpEnd >= downsampleTaps)
      idxSmpEnd -= downsampleTaps;

    idxSmp[i][0] = idxSmpStart;
    idxSmp[i][1] = idxSmpEnd;
  }

  for (size_t ch = 0; ch < (VCT_TOTAL + NUM_AIN); ch++) {
    q15_t result;
    bool  active = (ch < NUM_V) ? channelActive[ch]
                   : (ch < VCT_TOTAL)
                       ? channelActive[mapLogCT[ch - NUM_V] + NUM_V]
                       : ecmCfg.ainActive[0];

    if (active) {
      int32_t intRes = (int32_t)coeffMid * (int32_t)dspBuffer[idxMid].smp[ch];

      for (size_t fir = 0; fir < (COEFF_UNIQUE_NUM - 1); fir++) {
        const int32_t coeff = (int32_t)firCoeffs[fir];
        intRes += coeff * ((int32_t)dspBuffer[idxSmp[fir][0]].smp[ch] +
                           (int32_t)dspBuffer[idxSmp[fir][1]].smp[ch]);
      }
      /* result is in Q26 format, input in Q11, FIR is Q15 */
      result = __STRUNCATE(intRes);

    } else {
      result = 0;
    }
    if (ch < NUM_V) {
      pDst->smpV[ch] = result;
    } else if (ch < VCT_TOTAL) {
      /* Map the logical input to the CT channel */
      pDst->smpCT[mapLogCT[ch - NUM_V]] = result;
    } else {
      /* Analog inputs are d.c. coupled, remove offset */
      pDst->smpAnalog[0] = (uint32_t)(result + (1u << (ADC_RES_BITS - 1u)));
    }
  }

  /* Each injection is 2 samples */
  idxInj += 2u;
  if (idxInj > (downsampleTaps - 1)) {
    idxInj -= (downsampleTaps);
  }
}

RAMFUNC ECM_STATUS_t ecmInjectSample(void) {
  bool               pend1s      = false;
  bool               reportReady = false;
  static SampleSet_t sampleBuffer[PROC_DEPTH];
  static uint32_t    t_RepLast = 0;
  uint32_t           t_start   = 0;
  bool               zcFlag    = false;

  static size_t idxInject = 0;

  if (0 != ecmCfg.timeMicros) {
    t_start = (*ecmCfg.timeMicros)();
  }

  ecmFilterSample(&sampleBuffer[idxInject]);
  accumCollecting->numSamples++;

  for (size_t idxV = 0; idxV < NUM_V; idxV++) {
    if (channelActive[idxV]) {
      int32_t V = sampleBuffer[idxInject].smpV[idxV];
      accumCollecting->processV[idxV].sumV_sqr += ssqr64(V);
      accumCollecting->processV[idxV].sumV_deltas += V;
    }
  }

  /* 3-phase L-L values. Conventionally, line crossings go 1->2->3, so capture
   * correct differences. */
  if (threePhase) {
    int32_t v1   = sampleBuffer[idxInject].smpV[0];
    int32_t v2   = sampleBuffer[idxInject].smpV[1];
    int32_t v3   = sampleBuffer[idxInject].smpV[2];
    int32_t v1v2 = v1 - v2;
    int32_t v2v3 = v2 - v3;
    int32_t v3v1 = v3 - v1;
    accumCollecting->processV[3].sumV_sqr += ssqr64(v1v2);
    accumCollecting->processV[3].sumV_deltas += v1v2;
    accumCollecting->processV[4].sumV_sqr += ssqr64(v2v3);
    accumCollecting->processV[4].sumV_deltas += v2v3;
    accumCollecting->processV[5].sumV_sqr += ssqr64(v3v1);
    accumCollecting->processV[5].sumV_deltas += v3v1;
  }

  for (size_t idxCT = 0; idxCT < NUM_CT; idxCT++) {
    if (channelActive[idxCT + NUM_V]) {
      size_t thisCTidx = (idxInject - ecmCfg.ctCfg[idxCT].idxInterpolateCT) &
                         (PROC_DEPTH - 1u);

      size_t thisVidx =
          (idxInject - ecmCfg.ctCfg[idxCT].idxInterpolateV) & (PROC_DEPTH - 1u);

      size_t lastVidx = (thisVidx - 1u) & (PROC_DEPTH - 1u);

      int32_t thisCT = sampleBuffer[thisCTidx].smpCT[idxCT];

      size_t  v1    = ecmCfg.ctCfg[idxCT].vChan1;
      size_t  v2    = ecmCfg.ctCfg[idxCT].vChan2;
      int32_t thisV = sampleBuffer[thisVidx].smpV[v1];
      int32_t lastV = sampleBuffer[lastVidx].smpV[v1];

      accumCollecting->processCT[idxCT].sumPA[0] += (int64_t)(thisCT * lastV);
      accumCollecting->processCT[idxCT].sumPB[0] += (int64_t)(thisCT * thisV);
      accumCollecting->processCT[idxCT].sumI_sqr += (int64_t)(thisCT * thisCT);
      accumCollecting->processCT[idxCT].sumI_deltas += thisCT;

      /* L-L load */
      if (v1 != v2) {
        thisV = sampleBuffer[thisVidx].smpV[v2];
        lastV = sampleBuffer[lastVidx].smpV[v2];
        accumCollecting->processCT[idxCT].sumPA[1] += (int64_t)(thisCT * lastV);
        accumCollecting->processCT[idxCT].sumPB[1] += (int64_t)(thisCT * thisV);
      }
    }
  }

  if (ecmCfg.ainActive[0]) {
    accumCollecting->analog[0] += sampleBuffer[idxInject].smpAnalog[0];
  }

  /* Flag if there has been a (-) -> (+) crossing, always on V1. Check for
   * zero-crossing, swap buffers and pend event.
   */
  uint32_t timeNow_us = (ecmCfg.timeMicros != 0) ? (*ecmCfg.timeMicros)() : 0;
  if (zeroCrossingSW(sampleBuffer[idxInject].smpV[0], timeNow_us)) {

    zcFlag   = true;
    t_ZClast = timeNow_us;

    if (0 == discardCycles) {
      accumCollecting->cycles++;
    } else {
      discardCycles--;
      if (0 == discardCycles) {
        accumSwapClear();
        accumCollecting->tStart_us = (*ecmCfg.timeMicros)();
      }
    }
  }

  /* If no zero-crossing has been detected in 100 ms, fall back to assumed
   * Vrms (or time-based reporting if assumedVrms not configured) */
  if ((*ecmCfg.timeMicrosDelta)(t_ZClast) > 100000u) {
    useAssumedV = true;
    /* Force discard phase to complete if stuck waiting for valid crossings */
    if (discardCycles > 0) {
      discardCycles = 0;
      accumSwapClear();
      accumCollecting->tStart_us = (*ecmCfg.timeMicros)();
    }
  } else {
    useAssumedV = false;
  }

  uint32_t tRepLastDelta = (*ecmCfg.timeMicrosDelta)(t_RepLast);

  /* Flag one second before the report is due to allow slow sensors to
   * sample. For example, DS18B20 requires 750 ms to sample.
   */
  bool pend1sNoVAC =
      ecmCfg.reportTime_us >= 1000000u
          ? useAssumedV && (tRepLastDelta > (ecmCfg.reportTime_us - 1000000u))
          : false;
  bool pend1sCycles =
      accumCollecting->cycles == (ecmCfg.reportCycles - ecmCfg.mainsFreq);

  pend1s = pend1sNoVAC || pend1sCycles;

  /* Trigger conditions
   *   - Number of detected cycles
   *   - Report time if no V AC sensed
   *   - A manual trigger (sync'd to cycle if VAC present)
   */
  bool repCycles  = (accumCollecting->cycles >= ecmCfg.reportCycles);
  bool repTime    = useAssumedV && (tRepLastDelta > ecmCfg.reportTime_us);
  bool repTrigger = processTrigger && (useAssumedV || zcFlag);

  if (repCycles || repTime || repTrigger) {
    accumSwapClear();

    accumCollecting->tStart_us = (*ecmCfg.timeMicros)();
    accumProcessing->tDelta_us =
        (*ecmCfg.timeMicrosDelta)(accumProcessing->tStart_us);

    t_RepLast      = accumCollecting->tStart_us;
    processTrigger = false;
    reportReady    = true;
  }

  perfActive->numSlices++;
  perfActive->microsSlices += (*ecmCfg.timeMicrosDelta)(t_start);

  /* Advance injection point, masking for overflow */
  idxInject = (idxInject + 1u) & (PROC_DEPTH - 1u);

  return reportReady ? ECM_REPORT_COMPLETE
                     : (pend1s ? ECM_PEND_1S : ECM_CYCLE_ONGOING);
}

ECMPerformance_t *ecmPerformance(void) {
  swapPtr((void **)&perfActive, (void **)&perfIdle);
  (void)memset(perfActive, 0, sizeof(*perfActive));

  return perfIdle;
}

ECMDataset_t *ecmProcessSet(void) {
  uint32_t  t_start = 0;
  CalcRMS_t rms;

  t_start = (*ecmCfg.timeMicros)();

  /* Reused constants */
  const uint32_t numSamples    = accumProcessing->numSamples;
  const uint64_t numSamplesSqr = usqr64(numSamples);
  rms.numSamples               = numSamples;

  /* Choose if using the assumed time, or cycle locked real time */
  const uint32_t t_dividend =
      useAssumedV ? ecmCfg.reportTime_us : accumProcessing->tDelta_us;
  const float timeTotal = qfp_fdiv(qfp_uint2float(t_dividend), 1000000.0f);
  datasetProc.wallTime  = timeTotal;

  for (size_t idxV = 0; idxV < NUM_V; idxV++) {
    if (channelActive[idxV]) {
      rms.cal    = ecmCfg.vCfg[idxV].voltageCal;
      rms.sDelta = accumProcessing->processV[idxV].sumV_deltas;
      rms.sSqr   = accumProcessing->processV[idxV].sumV_sqr;

      float voltage = useAssumedV ? ecmCfg.assumedVrms : calcRMS(&rms);

      /* Check if signal amplitude is sufficient (not just noise).
       * Threshold: ~0.5V indicates no sensor connected (just ADC noise) */
      if (!useAssumedV && (voltage < 0.5f)) {
        voltage = 0.0f;
      }

      datasetProc.rmsV[idxV] = voltage;
    } else {
      datasetProc.rmsV[idxV] = 0.0f;
    }
  }

  if (threePhase) {
    for (size_t i = 0; i < 3; i++) {
      rms.cal    = ecmCfg.vCfg[i].voltageCal;
      rms.sDelta = accumProcessing->processV[i + NUM_V].sumV_deltas;
      rms.sSqr   = accumProcessing->processV[i + NUM_V].sumV_sqr;

      float voltage = useAssumedV ? ecmCfg.assumedVrms : calcRMS(&rms);

      /* Check if signal amplitude is sufficient (not just noise) */
      if (!useAssumedV && (voltage < 0.5f)) {
        voltage = 0.0f;
      }

      datasetProc.rmsV[i + NUM_V] = voltage;
    }
  }

  /* Frequency; only V1 considered as assumed synchronous.
   * Account for overflow on long acquisition times.
   */
  uint32_t cycles_scaled = accumProcessing->cycles;
  uint32_t tDelta_scaled = accumProcessing->tDelta_us;
  while (cycles_scaled > 4250u) {
    cycles_scaled = cycles_scaled / 2u;
    tDelta_scaled = tDelta_scaled / 2u;
  }

  datasetProc.freqV = qfp_fdiv(qfp_uint2float(cycles_scaled * 1000000u),
                               qfp_uint2float(tDelta_scaled));

  for (size_t idxCT = 0; idxCT < NUM_CT; idxCT++) {
    if (channelActive[idxCT + NUM_V]) {

      if (ecmCfg.ctCfg[idxCT].recalcXY) {
        ecmConfigChannel(idxCT + NUM_V);
      }

      int32_t idxV1 = ecmCfg.ctCfg[idxCT].vChan1;
      int32_t idxV2 = ecmCfg.ctCfg[idxCT].vChan2;

      // RMS Current
      rms.cal    = ecmCfg.ctCfg[idxCT].ctCal;
      rms.sDelta = accumProcessing->processCT[idxCT].sumI_deltas;
      rms.sSqr   = accumProcessing->processCT[idxCT].sumI_sqr;
      datasetProc.CT[idxCT].rmsI = calcRMS(&rms);

      // Power and energy
      float sumEnergy = qfp_fadd(
          (qfp_fmul(qfp_int642float(accumProcessing->processCT[idxCT].sumPA[0]),
                    ecmCfg.ctCfg[idxCT].phaseX[0])),
          (qfp_fmul(qfp_int642float(accumProcessing->processCT[idxCT].sumPB[0]),
                    ecmCfg.ctCfg[idxCT].phaseY[0])));

      int64_t vi_offset =
          smul64(rms.sDelta, accumProcessing->processV[idxV1].sumV_deltas);

      float powerNow;
      if (useAssumedV) {
        powerNow = qfp_fmul(datasetProc.CT[idxCT].rmsI, ecmCfg.assumedVrms);
      } else {
        powerNow = qfp_fdiv(sumEnergy, qfp_uint2float(numSamples));
        powerNow =
            qfp_fsub(powerNow, qfp_fdiv(qfp_int642float(vi_offset),
                                        qfp_uint642float(numSamplesSqr)));
        powerNow = qfp_fmul(powerNow,
                            qfp_fmul(rms.cal, ecmCfg.vCfg[idxV1].voltageCal));
      }

      if (idxV1 != idxV2) {
        sumEnergy = qfp_fadd(
            (qfp_fmul(
                qfp_int642float(accumProcessing->processCT[idxCT].sumPA[1]),
                ecmCfg.ctCfg[idxCT].phaseX[1])),
            (qfp_fmul(
                qfp_int642float(accumProcessing->processCT[idxCT].sumPB[1]),
                ecmCfg.ctCfg[idxCT].phaseY[1])));

        vi_offset =
            smul64(rms.sDelta, accumProcessing->processV[idxV2].sumV_deltas);

        float powerNow2 = qfp_fdiv(sumEnergy, qfp_uint2float(numSamples));
        powerNow2 =
            qfp_fsub(powerNow2, qfp_fdiv(qfp_int642float(vi_offset),
                                         qfp_uint642float(numSamplesSqr)));
        powerNow2 = qfp_fmul(powerNow2,
                             qfp_fmul(rms.cal, ecmCfg.vCfg[idxV2].voltageCal));
        powerNow  = qfp_fsub(powerNow, powerNow2);
      }

      // Power factor
      float rmsV;
      if (useAssumedV) {
        rmsV = ecmCfg.assumedVrms;
      } else {
        if (idxV1 == idxV2) {
          rmsV = datasetProc.rmsV[idxV1];
        } else {
          if (0 == idxV1) {
            if (1 == idxV2) {
              /* V1-V2 */
              rmsV = datasetProc.rmsV[3];
            } else {
              /* V1-V3 */
              rmsV = datasetProc.rmsV[4];
            }
          } else {
            /* V2-V3 */
            rmsV = datasetProc.rmsV[5];
          }
        }
      }

      float VA   = qfp_fmul(datasetProc.CT[idxCT].rmsI, rmsV);
      float pf   = qfp_fdiv(powerNow, VA);
      bool  pf_b = ((pf > 1.05f) || (pf < -1.05f) || (pf != pf));

      datasetProc.CT[idxCT].pf = pf_b ? 0.0f : pf;

      // Energy and power, rounding to nearest integer
      datasetProc.CT[idxCT].realPower =
          qfp_float2int_z(qfp_fadd(powerNow, 0.5f));
      datasetProc.CT[idxCT].apparentPower = qfp_float2int_z(qfp_fadd(VA, 0.5f));

      // REVISIT : Consider double precision here, some truncation observed
      float energyNow = qfp_fmul(powerNow, timeTotal);
      energyNow       = qfp_fadd(energyNow, residualEnergy[idxCT]);
      int32_t whNow   = qfp_float2int_z(qfp_fdiv(energyNow, 3600.0f));

      datasetProc.CT[idxCT].wattHour += whNow;
      residualEnergy[idxCT] = qfp_fsub(energyNow, qfp_int2float(whNow * 3600));

    } else {
      /* Zero otherwise, but keep wattHour so it is retained even if disabled */
      datasetProc.CT[idxCT].apparentPower = 0;
      datasetProc.CT[idxCT].pf            = 0;
      datasetProc.CT[idxCT].realPower     = 0;
      datasetProc.CT[idxCT].rmsI          = 0;
    }
  }

  datasetProc.ain =
      ecmCfg.ainActive[0]
          ? (uint16_t)UDivRound(accumProcessing->analog[0], numSamples)
          : 0u;

  perfActive->numCycles++;
  perfActive->microsCycles += (*ecmCfg.timeMicrosDelta)(t_start);

  return &datasetProc;
}

void ecmProcessSetTrigger(void) { processTrigger = true; }
