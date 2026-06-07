/**************************************************************************
*  Copyright (c) 2026 by Michael Fischer (www.emb4fun.de).
*  All rights reserved.
*
*  Created with the support of Google AI,
*  thanks for the documentation.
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
#define __PI_CTRL_C__

/*=======================================================================*/
/*  Includes                                                             */
/*=======================================================================*/
#include <stdint.h>
#include <stdlib.h>
#include "pi_ctrl.h"

/*=======================================================================*/
/*  All code exported                                                    */
/*=======================================================================*/

/*
 * Initialize a PI controller instance (PTP Servo style).
 *
 * @param pi            Controller state (must not be NULL).
 * @param kp            Proportional gain.
 * @param ki            Integral gain.
 * @param integral_max  Maximum allowed frequency drift to learn (in ppb).
 * @param out_max       Absolute hardware limit for total correction (in ppb).
 */
void pi_ctrl_init (pi_ctrl_t *pi, float kp, float ki, float integral_max, float out_max)
{
   if (pi != NULL)
   {
      pi->kp           = kp;
      pi->ki           = ki;
      pi->integral     = 0.0;     
      pi->integral_max = integral_max;
      pi->out_max      = out_max;
   }
   
} /* pi_ctrl_init */


/*
 * Reset the integral term of the PI controller to zero.
 *
 * Use after a hard time step or when discarding past error history so the
 * integrator does not carry obsolete state.
 *
 * @param pi  Controller state (must not be NULL).
 */
void pi_ctrl_reset (pi_ctrl_t *pi)
{
   if (pi != NULL)
   {
      pi->integral = 0.0;     
   }

} /* pi_ctrl_reset */


/*
 * PI control step: compute frequency correction from time error.
 *
 * Implements a PTP-style servo where the integrator directly 
 * accumulates the frequency offset (drift) in ppb.
 *
 * Formula:
 *   integral += error * ki * dt
 *   output    = (error * kp) + integral
 *
 * @param pi      Controller state (must not be NULL).
 * @param offset  Instantaneous error (e.g. time offset in ns).
 * @param dt      Elapsed time since the last update, in seconds.
 *
 * @return  Combined P+I correction in ppb. Returns 0.0 if pi is NULL.
 */
float pi_ctrl_step (pi_ctrl_t *pi, int32_t offset, float dt)
{
   float p_term;     // Proportional part (immediate reaction to current error)
   float error;      // Current error as float for calculation
   float corr_ppb;   // Combined correction output in ppb

   if (pi != NULL)
   {
      // Convert input offset to float for processing
      error = (float)offset;

      // 1. Calculate Proportional Term
      p_term = pi->kp * error;

      // 2. Update Integral Accumulator (PTP Style)
      // The integrator now directly holds the learned drift in ppb.
      pi->integral += error * (pi->ki * dt);

      // 3. Anti-Windup: Clamp the learned drift to reasonable bounds
      if (pi->integral >  pi->integral_max) pi->integral =  pi->integral_max;
      if (pi->integral < -pi->integral_max) pi->integral = -pi->integral_max;

      // 4. Calculate total frequency adjustment (P + learned I)
      corr_ppb = p_term + pi->integral;

      // 5. Output Saturation: Hardware protection limit
      if (corr_ppb >  pi->out_max) corr_ppb =  pi->out_max;
      if (corr_ppb < -pi->out_max) corr_ppb = -pi->out_max;      
      
      // For later used by some statistics
      pi->p_term   = p_term;
      pi->corr_ppb = corr_ppb;
   }
   else
   {
      corr_ppb = 0.0;
   }      

   return corr_ppb;
} /* pi_ctrl_step */

/*** EOF ***/
