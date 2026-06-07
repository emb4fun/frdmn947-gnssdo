/**************************************************************************
*  Copyright (c) 2026 by Michael Fischer (www.emb4fun.de).
*  All rights reserved.
*
*  Redistribution and use in source and binary forms, with or without
*  modification, are permitted provided that the following conditions
*  are met:
*
*  1. Redistributions of source code must retain the above copyright
*     notice, this list of conditions and the following disclaimer.
*
*  2. Redistributions in binary form must reproduce the above copyright
*     notice, this list of conditions and the following disclaimer in the
*     documentation and/or other materials provided with the distribution.
*
*  3. Neither the name of the author nor the names of its contributors may
*     be used to endorse or promote products derived from this software
*     without specific prior written permission.
*
*  THIS SOFTWARE IS PROVIDED BY THE COPYRIGHT HOLDERS AND CONTRIBUTORS
*  "AS IS" AND ANY EXPRESS OR IMPLIED WARRANTIES, INCLUDING, BUT NOT
*  LIMITED TO, THE IMPLIED WARRANTIES OF MERCHANTABILITY AND FITNESS
*  FOR A PARTICULAR PURPOSE ARE DISCLAIMED. IN NO EVENT SHALL
*  THE COPYRIGHT OWNER OR CONTRIBUTORS BE LIABLE FOR ANY DIRECT, INDIRECT,
*  INCIDENTAL, SPECIAL, EXEMPLARY, OR CONSEQUENTIAL DAMAGES (INCLUDING,
*  BUT NOT LIMITED TO, PROCUREMENT OF SUBSTITUTE GOODS OR SERVICES; LOSS
*  OF USE, DATA, OR PROFITS; OR BUSINESS INTERRUPTION) HOWEVER CAUSED
*  AND ON ANY THEORY OF LIABILITY, WHETHER IN CONTRACT, STRICT LIABILITY,
*  OR TORT (INCLUDING NEGLIGENCE OR OTHERWISE) ARISING IN ANY WAY OUT OF
*  THE USE OF THIS SOFTWARE, EVEN IF ADVISED OF THE POSSIBILITY OF
*  SUCH DAMAGE.
**************************************************************************/
#define __GNSS_SYNC_C__

/*
 * Thanks to the AI for its assistance in developing the algorithms for
 * RMS (root mean square) and clock drift calculations.
 */

/*=======================================================================*/
/*  Includes                                                             */
/*=======================================================================*/
#include <stdio.h>
#include <stdlib.h>
#include <string.h>
#include <math.h>
#include "tal.h"
#include "terminal.h"
#include "ipstack.h"
#include "gnss_sync.h"
#include "gnss_data.h"
#include "pi_ctrl.h"

#include "ethernetif.h"
#include "fsl_inputmux.h"
#include "fsl_port.h"
#include "fsl_ctimer.h"

/*
 * GNSS-PPS vs 1588-PPS synchronization: both edges captured onthe same
 * CTIMER, time error (TE) drives a PI control loop on the Ethernet PHC
 * (PTP Hardware Clock), UTC seconds are aligned from the GNSS UART
 * solution, and statistics (RMS TE, lock state) are maintained for
 * internal monitoring.
 */

/*=======================================================================*/
/*  All Structures and Common Constants                                  */
/*=======================================================================*/

/*
 * The antenna compensation ensures that the internal PTP clock (PHC) is
 * synchronized to the actual UTC event at the antenna, not just the
 * arrival time at the microcontroller pin. By adding 25ns to the measured
 * offset, the offset is forced to "advance" the internal clock to bridge
 * the time the signal spent traveling through the 5-meter cable.
 *
 * Antenna cable compensation: 5 meters corresponds to approx. 25ns delay
 * (Standard velocity of propagation for RG-174/RG-58 is about 5ns/m)
 */
#if !defined(GNSS_ANTENNA_DELAY_NS)
#define GNSS_ANTENNA_DELAY_NS    0
#endif

/*
 * CTIMER0 tick rate for PPS capture (must match offset scaling: ns = ticks * 20 / 3).
 */
#define CTIMER_TICKS_PER_SEC     150000000U

/*
 * There is a time elapse between querying the time and any potential
 * correction. This time is taken into account via the CORRECTION_OFFSET
 * value.
 */
#if defined(__RELEASE__)
#define CORRECTION_OFFSET        500
#endif

#if defined(__DEBUG__)
#define CORRECTION_OFFSET        850
#endif

/*
 * Tracking threshold parameter
 */
#define TRACKING_THRESHOLD_SEC   10

/*
 * Lock threshold parameter
 */
#define LOCK_THRESHOLD_SEC       10
#define LOCK_THRESHOLD_RMS_NS    50
#define LOCK_THRESHOLD_OFFSET_NS 50
#define LOCK_THRESHOLD_DRIFT_PPB 5.0F
#define LOCK_THRESHOLD_LOST_NS   100
#define LOCK_THRESHOLD_LOST_CNT  3

/*
 * Start with the controller if the offset is less than OFFSET_LIMIT_START_NS
 */
#define OFFSET_LIMIT_START_NS    1000

/*
 * ClockStep + ResetData when |offset| exceeds this (startup, bad capture, re-acquire).
 * Do not lower toward ~1 ms: a step every PPS on about +-1 ms TE causes sign ping-pong.
 * Smaller static path delay (typ. < 2 ms) is left to the frequency PI control loop.
 */
#define OFFSET_STEP_THRESHOLD_NS 2000000  /* 2 ms */

/*
 * Servo / lock state machine (HOLDOVER reserved for future use).
 */
typedef enum _lock_state_
{
   LS_FREERUN = 0,   /* Offset too large or not yet usable */
   LS_TRACKING,      /* Settling; collecting RMS / TE slope for lock decision */
   LS_LOCKED,        /* Met duration + RMS + TE-slope thresholds */
   LS_HOLDOVER       /* Not used in this build */
} lock_state_t;

/*
 * GNSS sync context: PPS TE samples drive RMS, lock logic.
 */
#define RMS_ARRAY_SIZE           100
#define DRIFT_ARRAY_SIZE         64
#define DRIFT_WINDOW_SEC         20
#define OFF10_ARRAY_SIZE         10

typedef struct _gnss_stat_
{
   uint64_t rmsArray[RMS_ARRAY_SIZE];
   uint64_t rmsSum;
   uint16_t rmsIdx;
   bool     rmsFull;
   uint32_t rmsNS;

   int32_t  driftArray[DRIFT_ARRAY_SIZE];
   int32_t  driftSum;
   uint16_t driftIdx;
   bool     driftFull;
   /* 
    * Estimated mean dTE/dt from TE samples: (TE_now-TE_past)/DRIFT_WINDOW_SEC.
    * TE in ns => ns/s; 1 ns/s == 1e-9 fractional freq == 1 ppb.
    */
   float    driftAvgPPB;
   
   /*
    * off10 stands for the 10-second moving mean value of the offset.
    */ 
   int32_t  off10Array[OFF10_ARRAY_SIZE];
   uint16_t off10Idx;
   
   int32_t  freqAdjust;

   uint32_t maxTE;

   float    updateInterval;

   uint32_t ppsCounter;
   uint32_t correctionCounter;

} gnss_stat_t;

typedef struct _gnss_ctx_
{
   bool           firstSync;
   int32_t        offset;
   int32_t        offsetLast;

   uint32_t       trackingCounter;

   uint32_t       lockCounter;
   lock_state_t   lock;
   uint32_t       lockStartTimeSec;

   gnss_stat_t    stat;

} gnss_ctx_t;

/*=======================================================================*/
/*  Definition of all global Data                                        */
/*=======================================================================*/

bool     _holdover_test = false;
int32_t  _qErrNextNs = 0;

/*=======================================================================*/
/*  Definition of all extern Data                                        */
/*=======================================================================*/

/*=======================================================================*/
/*  Definition of all local Data                                         */
/*=======================================================================*/

/*
 * Some TASK variables like stack and task control block.
 */
static OS_STACK (SyncStack,  TASK_GNSS_SYNC_STK_SIZE);
static OS_TCB   TCBSync;
static OS_SEMA  TimerSema;

static struct netif *_netif;

static volatile uint32_t pps_value;
static volatile uint32_t gps_value;
static volatile uint32_t pps_latched_value;
static volatile uint32_t gps_latched_value;
static volatile bool     pps_ready;
static volatile bool     gps_ready;

static pi_ctrl_t  pi;
static gnss_ctx_t gnss;

static int qErrNs = 0;

static int         socket;
struct sockaddr_in servaddr;

/*=======================================================================*/
/*  Definition of all local Procedures                                   */
/*=======================================================================*/

/*************************************************************************/
/*  CapDiffTicks                                                         */
/*                                                                       */
/*  GNSS capture minus PHC capture with 32-bit counter wrap folded to    */
/*  +/- half a second.                                                   */
/*                                                                       */
/*  In    : gps_cap, pps_cap                                             */
/*  Out   : none                                                         */
/*  Return: signed tick difference                                       */
/*************************************************************************/
static int32_t CapDiffTicks (uint32_t gps_cap, uint32_t pps_cap)
{
   int32_t diff = (int32_t)(gps_cap - pps_cap);

   if (diff > (int32_t)(CTIMER_TICKS_PER_SEC / 2U))
   {
      diff -= (int32_t)CTIMER_TICKS_PER_SEC;
   }
   else if (diff < -(int32_t)(CTIMER_TICKS_PER_SEC / 2U))
   {
      diff += (int32_t)CTIMER_TICKS_PER_SEC;
   }

   return(diff);
} /* CapDiffTicks */

/*************************************************************************/
/*  Timer0_IRQHandler                                                    */
/*                                                                       */
/*  In    : none                                                         */
/*  Out   : none                                                         */
/*  Return: none                                                         */
/*************************************************************************/
static void Timer0_IRQHandler (uint32_t flags)
{
   /*
    * Since the PPS signal has already generated an edge after the
    * GPS module is reset, but this edge is not valid, a startup
    * counter is used here.
    */
   static int gpsStartupCnt = 0;

   /*
    * Same CTIMER time base for:
    *   Capture_0: PHC PPS edge
    *   Capture_1: GNSS module PPS
    */
   if (flags & CTIMER_IR_CR0INT_MASK)
   {
      pps_value = CTIMER_GetCaptureValue(CTIMER0, kCTIMER_Capture_0);
      pps_ready = true;
   }

   if (flags & CTIMER_IR_CR1INT_MASK)
   {
      if (gpsStartupCnt < 3)
      {
         gpsStartupCnt++;
      }
      else
      {
         gps_value = CTIMER_GetCaptureValue(CTIMER0, kCTIMER_Capture_1);
         gps_ready = true;
      }
      /*
       * The time is transmitted slightly later after the PPS signal,
       * and the old time is no longer valid.
       */
      gnss_DataInvalidateTime();
   }

   if ((true == pps_ready) && (true == gps_ready))
   {
      pps_latched_value = pps_value;
      gps_latched_value = gps_value;
      pps_ready         = false;
      gps_ready         = false;

      OS_SemaSignalFromInt(&TimerSema);
   }

} /* Timer0_IRQHandler */

/*************************************************************************/
/*  CTIMER0_IRQHandler                                                   */
/*                                                                       */
/*  In    : none                                                         */
/*  Out   : none                                                         */
/*  Return: none                                                         */
/*************************************************************************/
void CTIMER0_IRQHandler (void)
{
   uint32_t status;

   TAL_CPU_IRQ_ENTER();

   /* Get Interrupt status flags */
   status = CTIMER_GetStatusFlags(CTIMER0);

   /* Clear the status flags that were set */
   CTIMER_ClearStatusFlags(CTIMER0, status);

   Timer0_IRQHandler(status);

   TAL_CPU_IRQ_EXIT();

   SDK_ISR_EXIT_BARRIER;
} /* CTIMER0_IRQHandler */

/*************************************************************************/
/*  InitCtimerClock                                                      */
/*                                                                       */
/*  In    : none                                                         */
/*  Out   : none                                                         */
/*  Return: none                                                         */
/*************************************************************************/
static void InitCtimerClock (void)
{
   CLOCK_SetClkDiv(kCLOCK_DivCtimer0Clk, 1u);
   CLOCK_AttachClk(kPLL0_to_CTIMER0);

} /* InitCtimerClock */

/*************************************************************************/
/*  InitCtimerPin                                                        */
/*                                                                       */
/*  In    : none                                                         */
/*  Out   : none                                                         */
/*  Return: none                                                         */
/*************************************************************************/
static void InitCtimerPin (void)
{
   CLOCK_EnableClock(kCLOCK_Port3);

   const port_pin_config_t port3_22_config = { /* Internal pull-up/down resistor is disabled */
                                               .pullSelect = kPORT_PullDisable,
                                               /* Low internal pull resistor value is selected. */
                                               .pullValueSelect = kPORT_LowPullResistor,
                                               /* Fast slew rate is configured */
                                               .slewRate = kPORT_FastSlewRate,
                                               /* Passive input filter is disabled */
                                               .passiveFilterEnable = kPORT_PassiveFilterDisable,
                                               /* Open drain output is disabled */
                                               .openDrainEnable = kPORT_OpenDrainDisable,
                                               /* Low drive strength is configured */
                                               .driveStrength = kPORT_LowDriveStrength,
                                               /* Pin is configured as CT_INP16 */
                                               .mux = kPORT_MuxAlt4,
                                               /* Digital input enabled */
                                               .inputBuffer = kPORT_InputBufferEnable,
                                               /* Digital input is not inverted */
                                               .invertInput = kPORT_InputNormal,
                                               /* Pin Control Register fields [15:0] are not locked */
                                               .lockRegister = kPORT_UnlockRegister };
   /* PORT3_22 is configured as CT_INP10 */
   PORT_SetPinConfig(PORT3, 22U, &port3_22_config);

   /*******************************************************************/

   const port_pin_config_t port3_23_config = { /* Internal pull-up/down resistor is disabled */
                                               .pullSelect = kPORT_PullDisable,
                                               /* Low internal pull resistor value is selected. */
                                               .pullValueSelect = kPORT_LowPullResistor,
                                               /* Fast slew rate is configured */
                                               .slewRate = kPORT_FastSlewRate,
                                               /* Passive input filter is disabled */
                                               .passiveFilterEnable = kPORT_PassiveFilterDisable,
                                               /* Open drain output is disabled */
                                               .openDrainEnable = kPORT_OpenDrainDisable,
                                               /* Low drive strength is configured */
                                               .driveStrength = kPORT_LowDriveStrength,
                                               /* Pin is configured as CT_INP16 */
                                               .mux = kPORT_MuxAlt4,
                                               /* Digital input enabled */
                                               .inputBuffer = kPORT_InputBufferEnable,
                                               /* Digital input is not inverted */
                                               .invertInput = kPORT_InputNormal,
                                               /* Pin Control Register fields [15:0] are not locked */
                                               .lockRegister = kPORT_UnlockRegister };
   /* PORT3_23 is configured as CT_INP11 */
   PORT_SetPinConfig(PORT3, 23U, &port3_23_config);

} /* InitCtimerPin */

/*************************************************************************/
/*  InitCtimerInput                                                      */
/*                                                                       */
/*  In    : none                                                         */
/*  Out   : none                                                         */
/*  Return: none                                                         */
/*************************************************************************/
static void InitCtimerInput (void)
{
   /* Enables the clock for INPUTMUX: Enables clock */
   CLOCK_EnableClock(kCLOCK_InputMux0);
   INPUTMUX_Init(INPUTMUX0);

   /* CTIMER0 CAP0 mux: CTIMER INP10 (PHC PPS path on this board). */
   INPUTMUX_AttachSignal(INPUTMUX0, 0U, kINPUTMUX_CtimerInp10ToTimer0Captsel);

   /* CTIMER0 CAP1 mux: CTIMER INP11 (GNSS PPS path on this board). */
   INPUTMUX_AttachSignal(INPUTMUX0, 1U, kINPUTMUX_CtimerInp11ToTimer0Captsel);

} /* InitCtimerInput */

/*************************************************************************/
/*  UpdateRMS                                                            */
/*                                                                       */
/*  Moving RMS of TE (ns): ring sum of offset^2 over RMS_ARRAY_SIZE.     */
/*                                                                       */
/*  In    : offset                                                       */
/*  Out   : none                                                         */
/*  Return: none                                                         */
/*************************************************************************/
static void UpdateRMS (int32_t offset)
{
   uint64_t value_sq = (uint64_t)((int64_t)offset * offset);

   if (false == gnss.stat.rmsFull)
   {
      gnss.stat.rmsArray[gnss.stat.rmsIdx] = value_sq;
      gnss.stat.rmsSum += value_sq;
      gnss.stat.rmsIdx++;

      gnss.stat.rmsNS = (uint32_t)sqrt((double)gnss.stat.rmsSum / gnss.stat.rmsIdx);

      if (gnss.stat.rmsIdx >= RMS_ARRAY_SIZE)
      {
         gnss.stat.rmsFull = true;
         gnss.stat.rmsIdx  = 0;
      }
   }
   else
   {
      gnss.stat.rmsSum -= gnss.stat.rmsArray[gnss.stat.rmsIdx];
      gnss.stat.rmsArray[gnss.stat.rmsIdx] = value_sq;
      gnss.stat.rmsSum += value_sq;

      gnss.stat.rmsNS = (uint32_t)sqrt((double)gnss.stat.rmsSum / RMS_ARRAY_SIZE);

      gnss.stat.rmsIdx = (gnss.stat.rmsIdx + 1) % RMS_ARRAY_SIZE;
   }

} /* UpdateRMS */

/*************************************************************************/
/*  UpdateDrift                                                          */
/*                                                                       */
/*  Active path: ring of TE samples -> driftAvgPPB = mean TE slope [ppb].*/
/*                                                                       */
/*  In    : offset                                                       */
/*  Out   : none                                                         */
/*  Return: none                                                         */
/*************************************************************************/
static void UpdateDrift (int32_t offset)
{
   /* Ring buffer of last DRIFT_ARRAY_SIZE TE samples at 1 Hz. */
   gnss.stat.driftArray[gnss.stat.driftIdx] = offset;

   uint16_t idx_now  = gnss.stat.driftIdx;
   gnss.stat.driftIdx = (gnss.stat.driftIdx + 1) % DRIFT_ARRAY_SIZE;

   if (gnss.stat.driftIdx == 0)
       gnss.stat.driftFull = true;

   /* Need one full lap before idx_past is DRIFT_WINDOW_SEC behind idx_now. */
   if (!gnss.stat.driftFull)
       return;

   /* Index of the TE sample taken DRIFT_WINDOW_SEC seconds ago. */
   uint16_t idx_past = (idx_now + DRIFT_ARRAY_SIZE - DRIFT_WINDOW_SEC) % DRIFT_ARRAY_SIZE;

   int32_t te_now  = gnss.stat.driftArray[idx_now];
   int32_t te_past = gnss.stat.driftArray[idx_past];

   /* 
    * Mean TE slope over DRIFT_WINDOW_SEC: (ns)/(s) == ppb of fractional frequency.
    * This mixes true clock offset rate with servo/quantization, use only as a lock KPI.
    * KPI = Key Performance Indicator.
    */
   gnss.stat.driftAvgPPB = (float)(te_now - te_past) / (float)DRIFT_WINDOW_SEC;

} /* UpdateDrift */

/*************************************************************************/
/*  UpdateGNSSStatistic                                                  */
/*                                                                       */
/*  Updates published offset, moving RMS, TE-slope buffer, and lock      */
/*  inputs after the PI step. Resets or freezes stats during firstSync.  */
/*                                                                       */
/*  In    : offset                                                       */
/*  Out   : none                                                         */
/*  Return: none                                                         */
/*************************************************************************/
static void UpdateGNSSStatistic (int32_t offset)
{
   gnss.offset          = offset;
   gnss.stat.freqAdjust = (int32_t)pi.integral;
   gnss.stat.ppsCounter++;

   /* Statistical Guard: Wait for settling */
   if (gnss.firstSync)
   {
      /* Only start stats if offset < OFFSET_LIMIT_START_NS */
      if (labs(offset) < OFFSET_LIMIT_START_NS)
      {
         gnss.firstSync = false;
      }
      else
      {
         /* Keep stats at zero while settling */
         gnss.stat.maxTE       = 0;
         gnss.stat.rmsNS       = 0;
         gnss.stat.driftAvgPPB = 0.0f;
         gnss.offsetLast       = offset;
         return;
      }
   }
   else
   {
      if (labs(offset) < OFFSET_LIMIT_START_NS)
      {
         UpdateRMS(offset);
         UpdateDrift(offset);
      }
      else
      {
         /* TE exploded beyond tracking band: treat as loss of sync. */
         gnss.lock = LS_FREERUN;
      }
   }

   gnss.offsetLast = offset;

} /* UpdateGNSSStatistic */

/*************************************************************************/
/*  ClockStep                                                            */
/*                                                                       */
/*  In    : offset                                                       */
/*  Out   : none                                                         */
/*  Return: none                                                         */
/*************************************************************************/
static void ClockStep (int64_t offset)
{
#if 1
   ethernet_ptp_set_timer_offset(_netif, offset);
#else
   uint64_t seconds;
   uint32_t nanoseconds;
   uint64_t time;

   ethernet_ptp_get_timer(_netif, &seconds, &nanoseconds);

   time = (seconds * 1e9) + nanoseconds;
   time = time - offset;

   seconds     = time / 1000000000;
   nanoseconds = time % 1000000000;

   ethernet_ptp_set_timer(_netif, seconds, nanoseconds);
#endif
} /* ClockStep */

/*************************************************************************/
/*  ClockSkew                                                            */
/*                                                                       */
/*  In    : tuning_ppb                                                   */
/*  Out   : none                                                         */
/*  Return: none                                                         */
/*************************************************************************/
static void ClockSkew (float tuning_ppb)
{
   ethernet_ptp_adjust_timer(_netif, tuning_ppb);

} /* ClockSkew */

/*************************************************************************/
/*  CheckLockStatus                                                      */
/*                                                                       */
/*  TRACKING -> LOCKED after LOCK_THRESHOLD_SEC seconds with RMS and     */
/*  TE-slope within limits. LOCKED -> TRACKING if |offset| spikes.       */
/*                                                                       */
/*  In    : offset                                                       */
/*  Out   : none                                                         */
/*  Return: none                                                         */
/*************************************************************************/
static void CheckLockStatus (int32_t offset)
{
   static uint8_t lostCount = 0;

   /*
    * FREERUN => TRACKING
    */
   bool freerun_to_tracking_cond = (labs(offset) < OFFSET_LIMIT_START_NS);

   if (LS_FREERUN == gnss.lock)
   {
      if (freerun_to_tracking_cond)
      {
         gnss.trackingCounter++;
      }
      else
      {
         if (gnss.trackingCounter > 0)
         {
            gnss.trackingCounter--;
         }
      }

      if (gnss.trackingCounter > TRACKING_THRESHOLD_SEC)
      {
         gnss.trackingCounter = 0;
         gnss.lock            = LS_TRACKING;
      }
   } /* end if (LS_FREERUN == gnss.lock) */

   /*******************************************************************/

   /*
    * TRACKING => LOCKED
    */
   bool tracking_to_lock_cond = (true                         == gnss.stat.rmsFull)        &&
                                (gnss.stat.rmsNS              <= LOCK_THRESHOLD_RMS_NS)    &&
                                (labs(offset)                 <= LOCK_THRESHOLD_OFFSET_NS) &&
                                (fabsf(gnss.stat.driftAvgPPB) <= LOCK_THRESHOLD_DRIFT_PPB);

   if (LS_TRACKING == gnss.lock)
   {
      if (tracking_to_lock_cond)
      {
         if (gnss.lockCounter < LOCK_THRESHOLD_SEC)
         {
            gnss.lockCounter++;
         }
         else
         {
            gnss.lock             = LS_LOCKED;
            gnss.lockStartTimeSec = OS_TimeGetSeconds();

            lostCount = 0;
         }
      }
      else
      {
         gnss.lockCounter = 0;
      }
   } /* end if (LS_TRACKING == gnss.lock) */

   /*******************************************************************/

   /*
    * LOCKED => TRACKING
    * LOCKED => FREERUN
    */
   if (LS_LOCKED == gnss.lock)
   {
      /* Check for LOCKED => FREERUN */
      if      (labs(offset) > OFFSET_LIMIT_START_NS)
      {
         gnss.lock        = LS_FREERUN;
         gnss.lockCounter = 0;
         gnss.stat.rmsNS  = 0;
         gnss.stat.maxTE  = 0;

         lostCount = 0;
      }
      /* Check for LOCKED => TRACKING */
      else if (labs(offset) > LOCK_THRESHOLD_LOST_NS)
      {
         lostCount++;
         if (lostCount >= LOCK_THRESHOLD_LOST_CNT)
         {
            gnss.lock        = LS_TRACKING;
            gnss.lockCounter = 0;
            gnss.stat.rmsNS  = 0;
            gnss.stat.maxTE  = 0;

            lostCount = 0;
         }
      }
      else
      {
         lostCount = 0;
      }
   } /* end if (LS_LOCKED == gnss.lock) */

   /*******************************************************************/

   /*
    * Peak |TE| since LOCKED (PPS); status label "Max time error (PPS)".
    */
   if (LS_LOCKED == gnss.lock)
   {
      if (labs(offset) > gnss.stat.maxTE)
      {
         gnss.stat.maxTE = labs(offset);
      }
   }

} /* CheckLockStatus */

/*************************************************************************/
/*  ResetData                                                            */
/*                                                                       */
/*  In    : none                                                         */
/*  Out   : none                                                         */
/*  Return: none                                                         */
/*************************************************************************/
static void ResetData (void)
{
  gnss.firstSync           = true;
  gnss.trackingCounter     = 0;
  gnss.lock                = LS_FREERUN;
  gnss.lockCounter         = 0;

  memset(gnss.stat.rmsArray, 0, sizeof(gnss.stat.rmsArray));
  gnss.stat.rmsSum         = 0;
  gnss.stat.rmsIdx         = 0;
  gnss.stat.rmsFull        = false;

  memset(gnss.stat.driftArray, 0, sizeof(gnss.stat.driftArray));
  gnss.stat.updateInterval = 1.0f;
  gnss.stat.driftSum       = 0;
  gnss.stat.driftIdx       = 0;
  gnss.stat.driftFull      = false;
  gnss.stat.driftAvgPPB    = 0.0f;
  
  memset(gnss.stat.off10Array, 0, sizeof(gnss.stat.off10Array));
  gnss.stat.off10Idx       = 0;

} /* ResetData */

/*************************************************************************/
/*  SendJSON                                                             */
/*                                                                       */
/*  In    : utc                                                          */
/*  Out   : none                                                         */
/*  Return: none                                                         */
/*************************************************************************/
static void SendJSON (int64_t utc)
{
   int               res;
   size_t            len;
   static sat_info_t info;
   static char       buffer[1024];
   static char       string[32];
   static uint32_t   counter = 0;

   snprintf(buffer, sizeof(buffer), "{");

   /* time_s */
   snprintf(string, sizeof(string), "\"time_s\":%lld,", utc);
   strcat(buffer, string);

   /* device */
   snprintf(string, sizeof(string), "\"device\":\"%s\",", GNSS_DEVICE_NAME);
   strcat(buffer, string);

   /* counter */
   counter++;
   snprintf(string, sizeof(string), "\"counter\":%ld,", counter);
   strcat(buffer, string);

   /* offset_ns */
   snprintf(string, sizeof(string), "\"offset_ns\":%ld,", gnss.offset);
   strcat(buffer, string);

   /* rms_ns */
   snprintf(string, sizeof(string), "\"rms_ns\":%lu,", gnss.stat.rmsNS);
   strcat(buffer, string);

   /* res_freq_ppb */
   snprintf(string, sizeof(string), "\"res_freq_ppb\":%f,", gnss.stat.driftAvgPPB);
   strcat(buffer, string);

   /* freq_adj_ppb */
   snprintf(string, sizeof(string), "\"freq_adj_ppb\":%ld,", gnss.stat.freqAdjust);
   strcat(buffer, string);

   /* pi_kp */
   snprintf(string, sizeof(string), "\"pi_kp\":%.3f,", pi.kp);
   strcat(buffer, string);

   /* pi_ki */
   snprintf(string, sizeof(string), "\"pi_ki\":%.3f,", pi.ki);
   strcat(buffer, string);

   /* pi_p_term */
   snprintf(string, sizeof(string), "\"pi_p_term\":%f,", pi.p_term);
   strcat(buffer, string);

   /* pi_integral */
   snprintf(string, sizeof(string), "\"pi_integral\":%f,", pi.integral);
   strcat(buffer, string);

   /* pi_corr_ppb */
   snprintf(string, sizeof(string), "\"pi_corr_ppb\":%f,", pi.corr_ppb);
   strcat(buffer, string);

   /* lock_status */
   snprintf(string, sizeof(string), "\"lock_status\":%d,", gnss.lock);
   strcat(buffer, string);

   /* lock_duration_s */
   uint32_t lockDuration = (LS_LOCKED == gnss.lock) ? OS_TimeGetSeconds() - gnss.lockStartTimeSec : 0;
   snprintf(string, sizeof(string), "\"lock_duration_s\":%lu,", lockDuration);
   strcat(buffer, string);

   /* pps_count */
   snprintf(string, sizeof(string), "\"pps_count\":%lu,", gnss.stat.ppsCounter);
   strcat(buffer, string);

   /* utc_correction */
   snprintf(string, sizeof(string), "\"utc_correction\":%lu,", gnss.stat.correctionCounter);
   strcat(buffer, string);


   gnss_DataGetSatInfo(&info);

   /* sat_used */
   snprintf(string, sizeof(string), "\"sat_used\":%u,", info.numSV);
   strcat(buffer, string);

   /* accuracy_ns */
   snprintf(string, sizeof(string), "\"accuracy_ns\":%lu,", info.tAcc);
   strcat(buffer, string);

   /* pdop */
   snprintf(string, sizeof(string), "\"pdop\":%.2f,", (float)info.pDOP * 0.01F);
   strcat(buffer, string);

   /* pos_fix */
   snprintf(string, sizeof(string), "\"pos_fix\":%u,", info.fixType);
   strcat(buffer, string);
   
   /* noisePerMS */
   snprintf(string, sizeof(string), "\"mon_hw_noise_per_ms\":%u,", info.noisePerMS);
   strcat(buffer, string);

   /* agcCnt */
   snprintf(string, sizeof(string), "\"mon_hw_agc_cnt\":%u,", info.agcCnt);
   strcat(buffer, string);

   /* aStatus */
   snprintf(string, sizeof(string), "\"mon_hw_a_status\":%u,", info.aStatus);
   strcat(buffer, string);

   /* flags */
   snprintf(string, sizeof(string), "\"mon_hw_flags\":%u,", info.flags);
   strcat(buffer, string);
   
   /* cwSuppression */
   snprintf(string, sizeof(string), "\"mon_hw_cw_suppression\":%u,", info.cwSuppression);
   strcat(buffer, string);

   /* avgCNOGps */
   snprintf(string, sizeof(string), "\"nav_sat_avg_cno_gps\":%.1f,", info.avgCNOGps);
   strcat(buffer, string);

   /* avgCNOGalileo */
   snprintf(string, sizeof(string), "\"nav_sat_avg_cno_gal\":%.1f,", info.avgCNOGalileo);
   strcat(buffer, string);

   /* avgCNOGlonass */
   snprintf(string, sizeof(string), "\"nav_sat_avg_cno_glo\":%.1f,", info.avgCNOGlonass);
   strcat(buffer, string);

   /* avgCNOGlobal */
   snprintf(string, sizeof(string), "\"nav_sat_avg_cno_global\":%.1f", info.avgCNOGlobal);
   strcat(buffer, string);


   strcat(buffer, "}");

   len = strlen(buffer);
   res = sendto(socket, (const char *)buffer, len, 0,
                       (struct sockaddr *)&servaddr, sizeof(struct sockaddr)); /*lint !e740*/
   (void)res;

} /* SendJSON */

/*************************************************************************/
/*  ClearOff10Buffer                                                     */
/*                                                                       */
/*  After "ClockStep" the moving mean must not contain pre-step samples. */
/*                                                                       */
/*  In    : none                                                         */
/*  Out   : none                                                         */
/*  Return: none                                                         */
/*************************************************************************/
static void ClearOff10Buffer (void)
{
   memset(gnss.stat.off10Array, 0, sizeof(gnss.stat.off10Array));
   gnss.stat.off10Idx = 0;

} /* ClearOff10Buffer */

/*************************************************************************/
/*  ProcessSyncPPS                                                       */
/*                                                                       */
/*  In    : none                                                         */
/*  Out   : none                                                         */
/*  Return: none                                                         */
/*************************************************************************/
static void ProcessSyncPPS (void)
{
   int32_t  diff_ticks;
   int32_t  offset;
   int32_t  off10;
   float    corr_ppb;
   uint32_t cap_pps;
   uint32_t cap_gps;
   uint32_t time = OS_TimeGet();

   /*
    * TE ~= GNSS PPS time minus PHC PPS time in ns (same CTIMER counter).
    * Use the latched pair from the ISR: in Release builds SyncTask can run
    * before this function while the next PPS ISR already overwrote pps_value
    * and gps_value (classic ~1 s offset spikes).
    */
   TAL_CPU_DISABLE_ALL_INTS();
   cap_pps = pps_latched_value;
   cap_gps = gps_latched_value;
   TAL_CPU_ENABLE_ALL_INTS();

   /* 
    * 1. Raw time difference in CTIMER ticks (GNSS capture - PHC capture).
    */
   diff_ticks = CapDiffTicks(cap_gps, cap_pps);

   /* 
    * 2. Scale ticks to ns (CTIMER frequency must match TicksToNanoseconds).
    */
   //offset = (int32_t)((float)diff_ticks * TicksToNanoseconds);
   //offset = (int32_t)(((int64_t)diff_ticks * 1000000000LL) / 150000000LL);
   offset = (int32_t)((int64_t)diff_ticks * 20 / 3);

   /* 
    * 3. Apply the antenna delay compensation.
    *
    *  Substract the delay to the GPS reference because the 'true' UTC time
    *  at the antenna tip is X ns ahead of the signal arrival at the pin.
    */
   offset -= GNSS_ANTENNA_DELAY_NS;

#if (GNSS_DATA_USE_UBX_MODE >= 1)
   /* 
    * 4. Apply the GNSS Sawtooth (Quantization Error) compensation.
    * qErr is in picoseconds (from UBX-TIM-TP). But is still converted
    * to nanoseconds at this point.
    */
   offset += qErrNs;
#endif

   /* 
    * Board-specific static delay between 1588-PPS and GNSS-PPS capture inputs.
    */
   offset -= GNSS_PPS_PATH_OFFSET_NS;

   if (labs(offset) > OFFSET_STEP_THRESHOLD_NS)
   {
      ClockStep(offset);
      pi_ctrl_reset(&pi);
      ResetData();
      ClearOff10Buffer();
   }
   else
   {
      if (false == _holdover_test)
      {
         corr_ppb = pi_ctrl_step(&pi, offset, 1.0f);
         ClockSkew(corr_ppb);
      }

      UpdateGNSSStatistic(offset);
   }

   CheckLockStatus(offset);

   /*
    * Compute the 10-seconds moving mean of the offsets.
    * For logging / trend only, PI control loop uses the current offset.
    */
   gnss.stat.off10Array[gnss.stat.off10Idx] = offset;
   gnss.stat.off10Idx = (gnss.stat.off10Idx + 1) % OFF10_ARRAY_SIZE;
   
   off10 = 0;
   for (int i = 0; i < OFF10_ARRAY_SIZE; i++)
   {
      off10 += gnss.stat.off10Array[i];
   }
   off10 = off10 / OFF10_ARRAY_SIZE;

   term_printf("time[%lu.%03lu]: offset: %4ld off10: %4ld rms: %3u drift: %5.2f maxte: %lu lockcnt: %u lock: %u\r\n",
               time / 1000, time % 1000, offset, off10, gnss.stat.rmsNS, gnss.stat.driftAvgPPB, gnss.stat.maxTE, gnss.lockCounter, gnss.lock);

} /* ProcessSyncPPS */

/*************************************************************************/
/*  SyncTask                                                             */
/*                                                                       */
/*  This is the GNSS-Sync task.                                          */
/*                                                                       */
/*  In    : task parameter                                               */
/*  Out   : none                                                         */
/*  Return: never                                                        */
/*************************************************************************/
static void SyncTask (void *p)
{
   int     rc;
   int64_t utc;

   (void)p;

   CTIMER_StartTimer(CTIMER0);

   while (1)
   {
      rc = OS_SemaWait(&TimerSema, 500);
      if (OS_RC_OK == rc)
      {
         ProcessSyncPPS();

         /*
          * The timer semaphore, TimerSema, is set when the
          * IEEE 1588-PPS and GPS-PPS signals are received. If both
          * signals are synchronized, a valid RMC message (if NMEA is used)
          * should be received within 250 ms at the latest.
          */
         OS_TimeDly(250);

         qErrNs = _qErrNextNs;

         utc = gnss_DataGetUTC();
         if (utc >= 0) /* Check if valid */
         {
            /*
             * Check if the IEEE 1588 seconds time matches the current
             * UTC time. If it does not, the IEEE 1588 seconds time must
             * be set.
             */
            uint64_t seconds;
            uint32_t nanoseconds;

            ethernet_ptp_get_timer(_netif, &seconds, &nanoseconds);
            if (seconds != (uint64_t)utc)
            {
               nanoseconds += CORRECTION_OFFSET;
               ethernet_ptp_set_timer(_netif, (uint64_t)utc, nanoseconds);
               gnss.stat.correctionCounter++;
            }

            SendJSON(utc);
         }

      }
   }

} /* SyncTask */

/*=======================================================================*/
/*  All code exported                                                    */
/*=======================================================================*/

/*************************************************************************/
/*  gnss_SyncStart                                                       */
/*                                                                       */
/*  In    : none                                                         */
/*  Out   : none                                                         */
/*  Return: none                                                         */
/*************************************************************************/
void gnss_SyncStart (struct netif *netif, ENET_Type *base)
{
   static bool startDone = false;

   (void)base;

   if (false == startDone)
   {
      ctimer_config_t ctimerConfig;

      _netif = netif;

      /* Use FRO HF clock for some of the ctimers */
      InitCtimerClock();

      /* Configure pins to use with the ctimer */
      InitCtimerPin();

      /* Route the GPIO to ctimer capture */
      InitCtimerInput();

      /*
       * Configure and initialize ctimer
       */
      ctimerConfig.mode     = kCTIMER_TimerMode;
      ctimerConfig.input    = kCTIMER_Capture_0;
      ctimerConfig.prescale = 0;
      CTIMER_Init(CTIMER0, &ctimerConfig);

      CTIMER_SetupCapture(CTIMER0, kCTIMER_Capture_0, kCTIMER_Capture_RiseEdge, true);
      CTIMER_SetupCapture(CTIMER0, kCTIMER_Capture_1, kCTIMER_Capture_RiseEdge, true);
      /* 
       * Both capture channels need CAPxI set in CCR (SetupCapture already does),
       * keep both enabled explicitly for clarity on MCX N947.
       */
      CTIMER_EnableInterrupts(CTIMER0, (uint32_t)(kCTIMER_Capture0InterruptEnable |
                                                 kCTIMER_Capture1InterruptEnable));

      OS_SemaCreate(&TimerSema, 0, 1);


      /*
       * Control parameters (tuned for MCX-N947 + u-blox M8N)
       *
       *  kp           = 1.5
       *  ki           = 0.08
       *  integral_max = 100000.0
       *  out_max      = 120000.0
       *
       */
      pi_ctrl_init(&pi, 1.5f, 0.08f, 100000.0f, 120000.0f);

      /* Initialize GNSS and TE data */
      memset(&gnss, 0x00, sizeof(gnss));
      ResetData();

      /* Start the GPS-Data support */
      gnss_DataStart();


      /*
       * Create socket and set to Non-blocking
       */
      socket = socket(AF_INET, SOCK_DGRAM, 0);
      int flags = fcntl(socket, F_GETFL, 0);
      fcntl(socket, F_SETFL, flags | O_NONBLOCK);

      memset(&servaddr, 0, sizeof(servaddr));
      servaddr.sin_family = AF_INET;
      servaddr.sin_port = htons(8094);
      servaddr.sin_addr.s_addr = inet_addr(IP_TELEGRAF_HOST);


      /* Create the GNSS-Sync task */
      OS_TaskCreate(&TCBSync, SyncTask, NULL, TASK_GNSS_SYNC_PRIORITY,
                    SyncStack, sizeof(SyncStack),
                    "GNSS-Sync");
   }

} /* gnss_SyncStart */

/*************************************************************************/
/*  gnss_OutputStatistic                                                 */
/*                                                                       */
/*  Prints a human-readable snapshot of sync state (terminal / UART).    */
/*                                                                       */
/*  In    : none                                                         */
/*  Out   : none                                                         */
/*  Return: none                                                         */
/*************************************************************************/
void gnss_OutputStatistic (void)
{
   static sat_info_t info;
   static char       buffer[32];
   int64_t           seconds;
   uint32_t          lockDuration;

   seconds = gnss_DataGetUTC();
   if (-1 == seconds)   /* invalid: fall back to last known UTC */
   {
      seconds = gnss_DataGetUTCLast();
   }

   gnss_DataGetSatInfo(&info);

   term_printf("\r\n");
   term_printf("GNSSDO status\r\n");
   term_printf("=======================================================\r\n");

   uint32_t uptimeSeconds = OS_TimeGetSeconds();
   uint32_t days          = uptimeSeconds / 86400;
   uint32_t hours         = (uptimeSeconds % 86400) / 3600;
   uint32_t min           = (uptimeSeconds % 3600) / 60;
   uint32_t sec           = uptimeSeconds % 60;

   term_printf("Uptime                       : %ud %02u:%02u:%02u\r\n",
               days, hours, min, sec);
   term_printf("Offset                       : %d ns\r\n", gnss.offset);

   term_printf("RMS time error (PPS)         : ");
   if (gnss.lock != LS_LOCKED)
   {
      term_printf("n/a (requires LOCKED)\r\n");
   }
   else
   {
      term_printf("%u ns\r\n", gnss.stat.rmsNS);
   }

   term_printf("Max time error (PPS)         : ");
   if (gnss.lock != LS_LOCKED)
   {
      term_printf("n/a (requires LOCKED)\r\n");
   }
   else
   {
      term_printf("%u ns\r\n", gnss.stat.maxTE);
   }

   /* Residual Frequency (compact display) */
   term_printf("Residual Frequency           : ");
   if (gnss.lock != LS_LOCKED)
   {
       term_printf("n/a (requires LOCKED)\r\n");
   }
   else if (false == gnss.stat.driftFull)
   {
       term_printf("n/a (insufficient data)\r\n");
   }
   else
   {
       term_printf("%+.2f ppb\r\n", gnss.stat.driftAvgPPB);
   }

   term_printf("Frequency Adjustment         : %+d ppb (servo output)\r\n",gnss.stat.freqAdjust);

   term_printf("Update interval              : %.1f seconds\r\n", gnss.stat.updateInterval);

   /* Note: if time_t is 32-bit, ctime_r is unsafe for seconds far from epoch. */
   term_printf("GNSS UTC                     : %s", ctime_r((time_t*)&seconds, buffer));

   term_printf("Lock Status                  : ");
   switch (gnss.lock)
   {
      case LS_FREERUN:  term_printf("FREERUN\r\n");                break;
      case LS_TRACKING: term_printf("TRACKING (stabilizing)\r\n"); break;
      case LS_LOCKED:   term_printf("LOCKED\r\n");                 break;
      default: /* Do nothing */                                    break;
   }

   lockDuration = (LS_LOCKED == gnss.lock) ? OS_TimeGetSeconds() - gnss.lockStartTimeSec : 0;
   term_printf("Lock Duration                : %u s\r\n", lockDuration);

   term_printf("PPS Count                    : %u\r\n", gnss.stat.ppsCounter);
   term_printf("UTC Corrections              : %u\r\n", gnss.stat.correctionCounter);

   term_printf("Satellites                   : %u used\r\n", info.numSV);
   term_printf("Time Accuracy Estimate (UTC) : %u ns\r\n", info.tAcc);
   term_printf("PDOP                         : %.2f\r\n", (float)info.pDOP * 0.01F);
   term_printf("C/NO (GPS)                   : %.1f dBHz\r\n", info.avgCNOGps);
   term_printf("C/NO (Galileo)               : %.1f dBHz\r\n", info.avgCNOGalileo);
   term_printf("C/NO (GLONASS)               : %.1f dBHz\r\n", info.avgCNOGlonass);
   term_printf("C/NO (Global)                : %.1f dBHz\r\n", info.avgCNOGlobal);
   
   term_printf("Noise level                  : %u\r\n", info.noisePerMS);
   term_printf("AGC Monitor                  : %u %%\r\n", info.agcCnt);
   term_printf("Antenna Status               : ");
   switch (info.aStatus)
   {
      case 0:  term_printf("INIT\r\n");      break;
      case 1:  term_printf("DONTKNOW\r\n");  break;
      case 2:  term_printf("OK\r\n");        break;
      case 3:  term_printf("SHORT\r\n");     break;
      case 4:  term_printf("OPEN\r\n");      break;
      default: /* Do nothing */              break;
   }
   term_printf("MON-HW Flags                 : 0x%02X\r\n", info.flags);
   term_printf("Jamming Level (0 to 255)     : %u\r\n", info.cwSuppression);

   term_printf("Position Fix                 : ");
   switch(info.fixType)
   {
      case 0: term_printf("no fix\r\n");                         break;
      case 1: term_printf("dead reckoning only\r\n");            break;
      case 2: term_printf("2D-FIX\r\n");                         break;
      case 3:
         if (info.diffSoln)
            term_printf("3D-FIX (DGPS corrections applied)\r\n");
         else
            term_printf("3D-FIX\r\n");
         break;
      case 4: term_printf("GNSS + dead reckoning combined\r\n"); break;
      case 5: term_printf("time only fix\r\n");                  break;
      default: /* Do nothing */                                  break;
   }

   if (false == info.validCurrLs)
   {
      term_printf("Leap Second                  : no valid information\r\n");
   }
   else
   {
      term_printf("Leap Second (GPS-UTC)        : %d ", info.currLs);
      switch (info.srcOfCurrLs)
      {
         case   0: term_printf("(source: default)\r\n");                                      break;
         case   1: term_printf("(source: time difference between GPS and GLONASS time)\r\n"); break;
         case   2: term_printf("(source: GPS)\r\n");                                          break;
         case   3: term_printf("(source: SBAS)\r\n");                                         break;
         case   4: term_printf("(source: BeiDou)\r\n");                                       break;
         case   5: term_printf("(source: Galileo)\r\n");                                      break;
         case   6: term_printf("(source: Aided data)\r\n");                                   break;
         case   7: term_printf("(source: Configured)\r\n");                                   break;
         case   8: term_printf("(source: NavIC)\r\n");                                        break;
         case 255:
         default : term_printf("(source: Unknown)\r\n");                                      break;
      }
   }

   //term_printf("Next Leap Second Event       : +1 s in 86400 s\r\n");
   //term_printf("Leap Second Source           : GPS\r\n");

   term_printf("\r\n");

} /* gnss_OutputStatistic */

/*** EOF ***/

