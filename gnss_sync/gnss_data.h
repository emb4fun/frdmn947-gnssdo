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
#if !defined(__GNSS_DATA_H__)
#define __GNSS_DATA_H__

/**************************************************************************
*  Includes
**************************************************************************/
#include <stdint.h>

/**************************************************************************
*  Global Definitions
**************************************************************************/

typedef struct _sat_info_
{
   uint32_t tAcc;          // PVT, Time accuracy estimate (UTC) 
   bool     diffSoln;      // PVT, Differential corrections were applied
   uint8_t  fixType;       // PVT, GNSSfix Type
   uint8_t  numSV;         // PVT, Number of satellites used in Nav Solution
   uint16_t pDOP;          // PVT, Position DOP
   
   uint8_t  srcOfCurrLs;   // TIMELS, Information source for the current number of leap seconds
   int8_t   currLs;        // TIMELS, Current number of leap seconds since start of GPS time (Jan 6, 1980)
   bool     validCurrLs;   // TIMELS, Valid current number of leap seconds value
   
   uint16_t noisePerMS;    // HW, Noise level as measured by the GPS core
   uint16_t agcCnt;        // HW, AGC Monitor, as percentage of maximum gain,range 0 to 8191 (100%)
   uint8_t  aStatus;       // HW, Status of the antenna supervisor state machine (0=INIT, 1=DONTKNOW, 2=OK, 3=SHORT, 4=OPEN)
   uint8_t  flags;         // HW, Flags 
   uint8_t  cwSuppression; // HW, CW interference suppression level, scaled (0 = no CW jamming, 255 = strong CW jamming)
   
   float    avgCNOGps;     // SAT, average carrier to noise ratio (signal strength) 
   float    avgCNOGalileo; // SAT, average carrier to noise ratio (signal strength) 
   float    avgCNOGlonass; // SAT, average carrier to noise ratio (signal strength) 
   float    avgCNOGlobal;  // SAT, average carrier to noise ratio (signal strength) 
   
} sat_info_t;

/**************************************************************************
*  Macro Definitions
**************************************************************************/

/**************************************************************************
*  Functions Definitions
**************************************************************************/

void    gnss_DataStart (void);
void    gnss_DataInvalidateTime (void);
int64_t gnss_DataGetUTC (void);
int64_t gnss_DataGetUTCLast (void);
void    gnss_DataGetSatInfo (sat_info_t *info);
 
#endif /* !__GNSS_DATA_H__ */

/*** EOF ***/
