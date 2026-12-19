#include "board_def.h"
#include "emon32_samd.h"

#include "driver_CLK.h"
#include "driver_TIME.h"
#include "emon32.h"
#include "pulse.h"

/*! @brief Common setup for 1 us resolution timer
 *  @param [in] delay : delay in us
 */
static void commonSetup(const uint32_t delay);
static void timerSync(Tc *tc);
static void timerTickRestoreRCONT(void);

static volatile uint32_t timeMillisCounter  = 0;
static volatile uint32_t timeSecondsCounter = 0;

static bool TIMER_DELAYInUse = false;

/* Queue sized for expected callback load:
 * - 1x EEPROM async write (needs up to 6 callbacks: header + multi-page data +
 * retries)
 * - Additional spare for concurrent operations
 */
#define TIMER_CALLBACK_QUEUE_SIZE 8u

typedef struct {
  TimerCallback_t callback;
  uint32_t        target_us;
  bool            active;
  bool            pending_exec; /* Set in ISR, cleared when executed */
} TimerCallbackEntry_t;

static volatile TimerCallbackEntry_t callbackQueue[TIMER_CALLBACK_QUEUE_SIZE] =
    {0};
static volatile uint32_t nextScheduledEvent_us = UINT32_MAX;

static void commonSetup(const uint32_t delay) {
  /* Unmask match interrrupt, zero counter, set compare value */
  TIMER_DELAY->COUNT32.INTENSET.reg = TC_INTENSET_MC0;
  TIMER_DELAY->COUNT32.COUNT.reg    = 0u;
  timerSync(TIMER_DELAY);
  TIMER_DELAY->COUNT32.CC[0].reg = delay;
  timerSync(TIMER_DELAY);
  TIMER_DELAY->COUNT32.CTRLA.bit.ENABLE = 1;
  timerSync(TIMER_DELAY);
}

static void timerSync(Tc *tc) {
  /* All STATUS registers are at the same offset, use COUNT32 for access */
  while (tc->COUNT32.STATUS.reg & TC_STATUS_SYNCBUSY)
    ;
}

/*! @brief Restore RCONT on TIMER_TICK after a core register write clears it.
 *  Writing to any core register (COUNT, CC[0], CC[1]) clears RCONT.
 *  RREQ must be set once after RCONT to start continuous mode (datasheet
 *  30.8.6). Must poll SYNCBUSY first to avoid CPU stall.
 */
static void timerTickRestoreRCONT(void) {
  timerSync(TIMER_TICK);
  TIMER_TICK->COUNT32.READREQ.reg =
      TC_READREQ_RCONT | TC_READREQ_RREQ | TC_READREQ_ADDR(0x10);
  timerSync(TIMER_TICK);
}

uint16_t timerADCPeriod(void) {
  return (F_TIMER_ADC / SAMPLE_RATE / VCT_TOTAL);
}

bool timerDelay_ms(uint16_t delay) { return timerDelay_us(delay * 1000u); }

bool timerDelay_us(uint32_t delay) {
  /* Return -1 if timer is already in use */
  if (TIMER_DELAYInUse) {
    return false;
  }

  TIMER_DELAYInUse = true;
  commonSetup(delay);

  /* Wait for timer to complete, then disable */
  while (0 == (TIMER_DELAY->COUNT32.INTFLAG.reg & TC_INTFLAG_MC0))
    ;
  TIMER_DELAY->COUNT32.INTENCLR.reg     = TC_INTENCLR_MC0;
  TIMER_DELAY->COUNT32.INTFLAG.reg      = TC_INTFLAG_MC0;
  TIMER_DELAY->COUNT32.CTRLA.bit.ENABLE = 0;

  TIMER_DELAYInUse = 0;
  return true;
}

void timerDisable(void) {
  TIMER_DELAY->COUNT32.CTRLA.bit.ENABLE = 0;
  NVIC_DisableIRQ(TIMER_DELAY_IRQn);
}

bool timerElapsedStart(void) {
  /* Return -1 if timer is already in use */
  if (TIMER_DELAYInUse) {
    return false;
  }

  TIMER_DELAYInUse = true;

  /* Mask match interrupt, zero counter, and start */
  TIMER_DELAY->COUNT32.INTENCLR.reg = TC_INTENCLR_MC0;
  TIMER_DELAY->COUNT32.COUNT.reg    = 0u;
  timerSync(TIMER_DELAY);
  TIMER_DELAY->COUNT32.CTRLA.bit.ENABLE = 1;
  timerSync(TIMER_DELAY);

  TIMER_DELAYInUse = false;
  return true;
}

uint32_t timerElapsedStop(void) {
  /* Disable timer, and return value of COUNT */
  __disable_irq();
  const uint32_t elapsed = TIMER_DELAY->COUNT32.COUNT.reg;
  __enable_irq();
  TIMER_DELAY->COUNT32.CTRLA.bit.ENABLE = 0;
  timerSync(TIMER_DELAY);
  return elapsed;
}

uint32_t timerMicros(void) {
  /* RCONT (Read Continuously) keeps COUNT synchronized from the timer clock
   * domain to the APB bus on every CLK_TCx edge (1 MHz). A single 32-bit
   * register read is atomic on Cortex-M0+, so no interrupt protection needed.
   *
   * IMPORTANT: RCONT is cleared by any write to a TC core register (COUNT,
   * CC[0], CC[1]). All such writes MUST call timerTickRestoreRCONT() after,
   * or this function will return stale values.
   */
  return TIMER_TICK->COUNT32.COUNT.reg;
}

uint32_t timerMicrosDelta(const uint32_t prevMicros) {
  uint32_t delta         = 0;
  uint32_t timeMicrosNow = timerMicros();

  /* Check for wrap (every ~1 h) */
  if (prevMicros > timeMicrosNow) {
    delta = (UINT32_MAX - prevMicros) + timeMicrosNow + 1u;
  } else {
    delta = timeMicrosNow - prevMicros;
  }

  return delta;
}

uint32_t timerMillis(void) { return timeMillisCounter; }

uint32_t timerMillisDelta(const uint32_t prevMillis) {
  uint32_t delta = 0;

  /* Check for wrap around (every 49 days, so rare!) */
  if (prevMillis > timeMillisCounter) {
    delta = (UINT32_MAX - prevMillis) + timeMillisCounter;
  } else {
    delta = timeMillisCounter - prevMillis;
  }
  return delta;
}

void timerSetup(void) {
  const bool srcIO = (bool)(emon32BoardRevision() > 1u);
  clkSetupTime(srcIO);
  const uint16_t div =
      srcIO ? TC_CTRLA_PRESCALER_DIV1 : TC_CTRLA_PRESCALER_DIV8;

  /* TIMER_ADC is used to trigger ADC sampling at constant rate. Enable APB
   * clock, run from generator 5 (GCLK_TIME) (OSC8M @ F_PERIPH).
   */
  PM->APBCMASK.reg |= TIMER_ADC_APBCMASK;
  GCLK->CLKCTRL.reg = GCLK_CLKCTRL_ID(TIMER_ADC_GCLK_ID) |
                      GCLK_CLKCTRL_GEN(GCLK_TIME) | GCLK_CLKCTRL_CLKEN;

  /* Configure as 16bit counter (F_PERIPH / 8) -> F_TIMER_ADC.
   * In MFRQ mode, the CC0 register is used as the period.
   */
  TIMER_ADC->COUNT16.CTRLA.reg = TC_CTRLA_MODE_COUNT16 | div |
                                 TC_CTRLA_WAVEGEN_MFRQ | TC_CTRLA_RUNSTDBY |
                                 TC_CTRLA_PRESCSYNC_RESYNC;

  /* TIMER_ADC MC0 match event to trigger ADC */
  TIMER_ADC->COUNT16.EVCTRL.bit.MCEO0 = 1;

  /* TIMER_ADC is running at 1 MHz, each tick is 1 us
   * PER, COUNT, and Enable require synchronisation (30.6.6)
   * COUNT is -1 to account for the wrap around
   */
  TIMER_ADC->COUNT16.CC[0].reg = (uint16_t)(timerADCPeriod() - 1u);
  timerSync(TIMER_ADC);
  TIMER_ADC->COUNT16.COUNT.reg = 0u;
  timerSync(TIMER_ADC);
  TIMER_ADC->COUNT16.CTRLA.bit.ENABLE = 1;
  timerSync(TIMER_ADC);

  /* TIMER_DELAY is used as the delay and elapsed time counter
   * Enable APB clock, set TIMER_DELAY to generator 3 @ F_PERIPH
   * Enable the interrupt for Compare Match, do not route to NVIC
   */
  PM->APBCMASK.reg |= TIMER_DELAY_APBCMASK;
  GCLK->CLKCTRL.reg = GCLK_CLKCTRL_ID(TIMER_DELAY_GCLK_ID) |
                      GCLK_CLKCTRL_GEN(GCLK_TIME) | GCLK_CLKCTRL_CLKEN;
  TIMER_DELAY->COUNT32.CTRLA.reg = TC_CTRLA_MODE_COUNT32 | div |
                                   TC_CTRLA_RUNSTDBY |
                                   TC_CTRLA_PRESCSYNC_RESYNC;

  /* TIMER_TICK is used for accurate microsecond time keeping and hardware
   * timer callback queue. Setup at 1 MHz (1 us), and route to NVIC for
   * callback queue (MC1). The 1 ms tick is now handled by SysTick.
   */
  PM->APBCMASK.reg |= TIMER_TICK_APBCMASK;
  GCLK->CLKCTRL.reg = GCLK_CLKCTRL_ID(TIMER_TICK_GCLK_ID) |
                      GCLK_CLKCTRL_GEN(GCLK_TIME) | GCLK_CLKCTRL_CLKEN;

  TIMER_TICK->COUNT32.CTRLA.reg = TC_CTRLA_SWRST;
  while (TIMER_TICK->COUNT32.CTRLA.reg & TC_CTRLA_SWRST)
    ;

  TIMER_TICK->COUNT32.CTRLA.reg = TC_CTRLA_MODE_COUNT32 | div |
                                  TC_CTRLA_RUNSTDBY | TC_CTRLA_PRESCSYNC_PRESC;

  /* MC1 will be enabled dynamically when callbacks are scheduled */
  NVIC_EnableIRQ(TIMER_TICK_IRQn);
  TIMER_TICK->COUNT32.CTRLA.bit.ENABLE = 1;
  timerSync(TIMER_TICK);

  /* Enable continuous read synchronization for COUNT register (0x10).
   * Without RCONT, each timerMicros() call must issue a one-shot READREQ
   * and wait for SYNCBUSY. There is a race: SYNCBUSY propagates from the
   * timer clock domain to the APB domain asynchronously, so polling it
   * immediately after writing RREQ can find it still clear from the
   * PREVIOUS sync, causing a stale COUNT read (observed as ~180 us jump).
   * With RCONT, hardware issues a read request on every CLK_TCx edge
   * (1 MHz), keeping the APB-side COUNT always fresh (within ~1 us).
   *
   * RREQ must be set once after RCONT to start continuous mode (datasheet
   * 30.8.6). RCONT is cleared by any write to a core register (COUNT, CC),
   * so timerTickRestoreRCONT() must be called after CC[1] writes.
   */
  timerTickRestoreRCONT();

  /* Setup SysTick for 1 ms periodic tick
   * Core clock is F_CORE, so (F_CORE / 1000) ticks = 1 ms
   */
  SysTick->LOAD = (F_CORE / 1000u) - 1u;
  SysTick->VAL  = 0u;
  SysTick->CTRL = SysTick_CTRL_CLKSOURCE_Msk | /* Use processor clock */
                  SysTick_CTRL_TICKINT_Msk |   /* Enable interrupt */
                  SysTick_CTRL_ENABLE_Msk;     /* Enable SysTick */
}

uint32_t timerUptime(void) { return timeSecondsCounter; }

void timerUptimeIncr(void) { timeSecondsCounter++; }

/* Timed callback queue implementation */

bool timerScheduleCallback(TimerCallback_t callback, uint32_t delay_us) {
  if (!callback) {
    return false;
  }

  /* Get current time OUTSIDE critical section */
  uint32_t current_us = timerMicros();
  uint32_t target_us  = current_us + delay_us;

  /* Short critical section - only memory operations */
  __disable_irq();

  /* Find an empty slot in the queue */
  size_t slot = SIZE_MAX;
  for (size_t i = 0; i < TIMER_CALLBACK_QUEUE_SIZE; i++) {
    if (!callbackQueue[i].active) {
      slot                          = i;
      callbackQueue[i].callback     = callback;
      callbackQueue[i].target_us    = target_us;
      callbackQueue[i].active       = true;
      callbackQueue[i].pending_exec = false;
      break;
    }
  }

  /* Check if this is the next event (memory read only) */
  uint32_t time_until_new  = target_us - current_us;
  uint32_t time_until_next = nextScheduledEvent_us - current_us;
  bool need_update = (slot != SIZE_MAX) && (time_until_new < time_until_next);

  if (need_update) {
    nextScheduledEvent_us = target_us;
  }

  __enable_irq(); /* End critical section BEFORE hardware access */

  /* Hardware register access OUTSIDE critical section */
  if (need_update) {
    TIMER_TICK->COUNT32.INTENSET.reg = TC_INTENSET_MC1;
    TIMER_TICK->COUNT32.CC[1].reg    = target_us;
    timerTickRestoreRCONT(); /* CC write clears RCONT; restore it */
  }

  return (slot != SIZE_MAX);
}

bool timerCancelCallback(TimerCallback_t callback) {
  if (!callback) {
    return false;
  }

  __disable_irq();

  for (size_t i = 0; i < TIMER_CALLBACK_QUEUE_SIZE; i++) {
    if (callbackQueue[i].active && callbackQueue[i].callback == callback) {
      callbackQueue[i].active = false;
      __enable_irq();
      return true;
    }
  }

  __enable_irq();
  return false;
}

bool timerCallbackPending(TimerCallback_t callback) {
  if (!callback) {
    return false;
  }

  __disable_irq();

  for (size_t i = 0; i < TIMER_CALLBACK_QUEUE_SIZE; i++) {
    if (callbackQueue[i].active && callbackQueue[i].callback == callback) {
      __enable_irq();
      return true;
    }
  }

  __enable_irq();
  return false;
}

/*! @brief Check callback queue and mark callbacks ready for execution (ISR)
 *  @param [in] current_us : current microsecond count
 *  @note Called from ISR - only sets flags, does NOT execute callbacks
 */
static void processCallbackQueue(uint32_t current_us) {
  uint32_t next_event = UINT32_MAX;
  bool     found_next = false;

  for (size_t i = 0; i < TIMER_CALLBACK_QUEUE_SIZE; i++) {
    if (callbackQueue[i].active) {
      /* Check if this callback is due (accounting for wrap) */
      uint32_t time_until = callbackQueue[i].target_us - current_us;

      if (time_until > 0x80000000u) {
        /* Time has passed - mark for execution in main loop */
        callbackQueue[i].pending_exec = true;
        callbackQueue[i].active       = false;
      } else {
        /* Still pending - check if it's the next event */
        if (!found_next || time_until < (next_event - current_us)) {
          next_event = callbackQueue[i].target_us;
          found_next = true;
        }
      }
    }
  }

  /* Update next scheduled event */
  if (found_next) {
    nextScheduledEvent_us         = next_event;
    TIMER_TICK->COUNT32.CC[1].reg = next_event;
    timerTickRestoreRCONT(); /* CC write clears RCONT; restore it */
  } else {
    /* No more pending events */
    nextScheduledEvent_us            = UINT32_MAX;
    TIMER_TICK->COUNT32.INTENCLR.reg = TC_INTENCLR_MC1;
  }
}

/*! @brief Execute pending callbacks (main loop context)
 *  @details Call this from main loop to execute callbacks marked by ISR
 *
 *  SAFETY INVARIANT: The callback pointer is read from volatile memory (line
 * 354) and used outside the critical section (line 360). This is safe because
 * of the following invariant maintained by processCallbackQueue():
 *    - When pending_exec is set TRUE, active is set FALSE (line 321-322)
 *    - Once active is FALSE, the ISR will never modify that queue entry
 *    - Therefore, callback pointer remains stable after pending_exec is set
 *
 *  This design avoids executing callbacks in ISR context while maintaining
 * safety.
 */
void timerProcessPendingCallbacks(void) {
  uint32_t current_us = timerMicros();

  for (size_t i = 0; i < TIMER_CALLBACK_QUEUE_SIZE; i++) {
    TimerCallback_t cb          = NULL;
    bool            should_exec = false;

    __disable_irq();

    if (callbackQueue[i].pending_exec) {
      /* Callback marked pending by ISR - execute it */
      should_exec                   = true;
      cb                            = callbackQueue[i].callback;
      callbackQueue[i].pending_exec = false;
    } else if (callbackQueue[i].active) {
      /* Check if this active callback is overdue (ISR may have missed it).
       * This handles the case where delay_us=0 and the compare interrupt
       * never fired because the counter already passed the target value.
       */
      uint32_t time_until = callbackQueue[i].target_us - current_us;
      if (time_until > 0x80000000u || time_until == 0) {
        /* Time has passed or is exactly now - execute it */
        should_exec             = true;
        cb                      = callbackQueue[i].callback;
        callbackQueue[i].active = false;
      }
    }

    __enable_irq();

    /* Execute callback in main loop context (safe, can block) */
    if (should_exec && cb) {
      cb();
    }
  }
}

/*! @brief SysTick interrupt handler for 1 ms periodic tick
 *  @details Handles millisecond counting and sets the 1kHz event flag
 */
void irq_handler_sys_tick(void) {
  timeMillisCounter++;
  /* Update the pulse counters, looking on different edges */
  pulseUpdate();
  emon32EventSet(EVT_TICK_1kHz);
}

/*! @brief TIMER_TICK interrupt handler for scheduled callbacks
 *  @details Handles the hardware timer callback queue (MC1)
 */
void IRQ_TIMER_TICK(void) {
  uint32_t intflags = TIMER_TICK->COUNT32.INTFLAG.reg;

  /* Handle scheduled callbacks (MC1) */
  if (intflags & TC_INTFLAG_MC1) {
    TIMER_TICK->COUNT32.INTFLAG.reg = TC_INTFLAG_MC1;
    uint32_t current_us             = timerMicros();
    processCallbackQueue(current_us);
  }
}
