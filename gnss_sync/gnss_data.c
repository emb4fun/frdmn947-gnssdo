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
#define __GNSS_NMEA_C__

/*=======================================================================*/
/*  Includes                                                             */
/*=======================================================================*/
#include <stdint.h>
#include <stdio.h>
#include "tal.h"
#include "terminal.h"
#include "gnss_data.h"

#include "fsl_gpio.h"

/*=======================================================================*/
/*  All Structures and Common Constants                                  */
/*=======================================================================*/

/*
 * The GNSS_DATA_USE_UBX_MODE setting determines
 * whether the NMEA or UBX protocol should be used.
 */
#if !defined(GNSS_DATA_USE_UBX_MODE)
   #error GNSS_DATA_USE_UBX_MODE must be defined in project.h;
#endif


typedef void (*func_t)(void);

typedef struct _gnss_time_
{
   bool     valid;
   int      day;
   int      mon;
   int      year;
   int      hour;
   int      min;
   int      sec;
   int64_t  utc;
} gnss_time_t;

typedef enum
{
   NMEA_IDLE = 0,
   NMEA_DATA
} nmea_state_t;

typedef enum
{
   UBX_SYNC_1 = 0,
   UBX_SYNC_2,
   UBX_CLASS,
   UBX_ID,
   UBX_LENGTH_1,
   UBX_LENGTH_2,
   UBX_PAYLOAD,
   UBX_CK_A,
   UBX_CK_B
} ubx_state_t;


/*
 * UBX-NAV-PVT Structure (0x01 0x07 - 92 bytes)
 * Navigation Position Velocity Time Solution
 */

#define PVT_VALID_DATE        0x01
#define PVT_VALID_TIME        0x02
#define PVT_FULLY_RESOLVED    0x04
#define PVT_VALID_DATA_TIME   (PVT_VALID_DATE | PVT_VALID_TIME | PVT_FULLY_RESOLVED)

#define PVT_FLAGS_gnssFixOK   (1 << 0)
#define PVT_FLAGS_diffSoln    (1 << 1)

typedef struct
{
   uint32_t iTOW;          // GPS time of week of the navigation epoch [ms]
   uint16_t year;          // Year (UTC) [y]
   uint8_t  month;         // Month, range 1..12 (UTC) [month]
   uint8_t  day;           // Day of month, range 1..31 (UTC) [d]
   uint8_t  hour;          // Hour of day, range 0..23 (UTC) [h]
   uint8_t  min;           // Minute of hour, range 0..59 (UTC) [min]
   uint8_t  sec;           // Seconds of minute, range 0..60 (UTC) [s]
   uint8_t  valid;         // Validity flags (validDate, validTime, fullyResolved, etc.)
   uint32_t tAcc;          // Time accuracy estimate (UTC) [ns]
   int32_t  nano;          // Fraction of second, range -1e9 .. 1e9 (UTC) [ns]
   uint8_t  fixType;       // GNSSfix Type (0: no fix, 2: 2D, 3: 3D, 4: GNSS+dead reckoning)
   uint8_t  flags;         // Navigation status flags
   uint8_t  flags2;        // Additional flags
   uint8_t  numSV;         // Number of satellites used in Nav Solution
   int32_t  lon;           // Longitude [1e-7 deg]
   int32_t  lat;           // Latitude [1e-7 deg]
   int32_t  height;        // Height above ellipsoid [mm]
   int32_t  hMSL;          // Height above mean sea level [mm]
   uint32_t hAcc;          // Horizontal accuracy estimate [mm]
   uint32_t vAcc;          // Vertical accuracy estimate [mm]
   int32_t  velN;          // NED north velocity [mm/s]
   int32_t  velE;          // NED east velocity [mm/s]
   int32_t  velD;          // NED down velocity [mm/s]
   int32_t  gSpeed;        // Ground Speed (2-D) [mm/s]
   int32_t  headMot;       // Heading of motion (2-D) [1e-5 deg]
   uint32_t sAcc;          // Speed accuracy estimate [mm/s]
   uint32_t headAcc;       // Heading accuracy estimate [1e-5 deg]
   uint16_t pDOP;          // Position DOP [0.01]
   uint8_t  reserved1[6];  // Reserved bytes
   int32_t  headVeh;       // Heading of vehicle (2-D) [1e-5 deg]
   int16_t  magDec;        // Magnetic declination [1e-2 deg]
   uint16_t magAcc;        // Magnetic declination accuracy [1e-2 deg]
} __attribute__((packed)) ubx_nav_pvt_t;


/*
 * UBX-NAV-TIMELS (0x01 0x26 - 24 bytes)
 * Information about Leap Seconds (GPS-UTC difference)
 */

#define TIMELS_VALID_validCurrLs (1 << 0) // Valid current number of leap seconds value.

typedef struct
{
   uint32_t iTOW;          // GPS time of week [ms]
   uint8_t  version;       // Message version (0x00 for current version)
   uint8_t  reserved1[3];  // Reserved
   uint8_t  srcOfCurrLs;   // Source for the current number of leap seconds
   int8_t   currLs;        // Current number of leap seconds since 1980 [s]
   uint8_t  srcOfLsChange; // Source for the future leap second event
   int8_t   lsChange;      // Leap second change at next event (+1, -1 or 0)
   uint32_t timeToLsEvent; // Time until next leap second event [s]
   uint16_t dateOfLsGpsWn; // GPS week number of next leap second event
   uint16_t dateOfLsGpsDn; // GPS day of week number of next leap second event
   uint8_t  reserved2[3];  // Reserved
   uint8_t  valid;         // Validity flags
} __attribute__((packed)) ubx_nav_timels_t;


/*
 * UBX-TIM-TP Structure (0x0D 0x01 - 16 bytes)
 * Time pulse time data
 */
typedef struct
{
   uint32_t towMS;         // Timepulse time-of-week [ms]
   uint32_t towSubMS;      // Timepulse time-of-week sub-millisecond [qtr ms / 2^32]
   int32_t  qErr;          // Quantization error [ps]
   uint16_t week;          // Timepulse week number
   uint8_t  flags;         // Bit 0: 0=GPS time, 1=UTC time
   uint8_t  reserved1;
} __attribute__((packed)) ubx_tim_tp_t;


/*
 * UBX-MON-HE Structure (0x0A 0x09 - 60 bytes)
 * Hardware status
 */
typedef struct
{
   uint32_t pinSel;        // Mask of pins set as peripheral/PIO
   uint32_t pinBank;       // Mask of pins set as bank A/B
   uint32_t pinDir;        // Mask of pins set as input/output
   uint32_t pinVal;        // Mask of pins value low/high
   uint16_t noisePerMS;    // Noise level as measured by the GPS core
   uint16_t agcCnt;        // AGC Monitor, as percentage of maximum gain,range 0 to 8191 (100%)
   uint8_t  aStatus;       // Status of the antenna supervisor state machine (0=INIT, 1=DONTKNOW, 2=OK, 3=SHORT, 4=OPEN)
   uint8_t  aPower;        // Current power status of antenna (0=OFF, 1=ON, 2=DONTKNOW)
   uint8_t  flags;         // Flags
   uint8_t  reserved1;     // Reserved
   uint32_t usedMask;      // Mask of pins that are used by the virtual pin manager
   uint8_t  VP[17];        // Array of pin mappings for each of the 17 physical pins
   uint8_t  cwSuppression; // CW interference suppression level, scaled (0 = no CW jamming, 255 = strong CW jamming)
   uint8_t  reserved2[2];  // Reserved
   uint32_t pinIrq;        // Mask of pins value using the PIO Irq
   uint32_t pullH;         // Mask of pins value using the PIO pull high resistor
   uint32_t pullL;         // Mask of pins value using the PIO pull low resistor
} __attribute__((packed)) ubx_mon_hw_t;


/*
 * UBX-NAV-SAT Structure (0x01 0x35 - 8 + 12 * numSvs)
 * Satellite information
 */
 
//  Header
typedef struct
{
   uint32_t iTOW;          // GPS time of week of the navigation epoch.
   uint8_t  version;       // Message version (0x01 for this version)
   uint8_t  numSvs;        // Number of satellites
   uint8_t  reserved1[2];  // Reserved
} __attribute__((packed)) ubx_nav_sat_header_t;

// Satellite

#define NAV_SAT_FLAGS_IN_USED    0x08

typedef struct 
{
   uint8_t  gnssId;        // GNSS identifier 
   uint8_t  svId;          // Satellite identifier
   uint8_t  cno;           // Carrier to noise ratio (signal strength)
   int8_t   elev;          // Elevation (range: +/-90), unknown if out of range
   int16_t  azim;          // Azimuth (range 0-360), unknown if elevation is out of range
   int16_t  prRes;         // Pseudorange residual
   uint32_t flags;         // Bitmask
} __attribute__((packed)) ubx_nav_sat_sv_t;


/*=======================================================================*/
/*  Definition of all global Data                                        */
/*=======================================================================*/

/*=======================================================================*/
/*  Definition of all extern Data                                        */
/*=======================================================================*/

extern int32_t  _qErrNextNs;

/*=======================================================================*/
/*  Definition of all local Data                                         */
/*=======================================================================*/

static const uint8_t disableGGA[] = {0xB5, 0x62, 0x06, 0x01, 0x03, 0x00, 0xF0, 0x00, 0x00, 0xFA, 0x0F};
static const uint8_t disableGLL[] = {0xB5, 0x62, 0x06, 0x01, 0x03, 0x00, 0xF0, 0x01, 0x00, 0xFB, 0x11};
static const uint8_t disableGSA[] = {0xB5, 0x62, 0x06, 0x01, 0x03, 0x00, 0xF0, 0x02, 0x00, 0xFC, 0x13};
static const uint8_t disableGSV[] = {0xB5, 0x62, 0x06, 0x01, 0x03, 0x00, 0xF0, 0x03, 0x00, 0xFD, 0x15};
static const uint8_t disableVTG[] = {0xB5, 0x62, 0x06, 0x01, 0x03, 0x00, 0xF0, 0x05, 0x00, 0xFF, 0x19};
static const uint8_t disableZDA[] = {0xB5, 0x62, 0x06, 0x01, 0x03, 0x00, 0xF0, 0x08, 0x00, 0x02, 0x1F};

#if (GNSS_DATA_USE_UBX_MODE >= 1)
static const uint8_t disableRMC[]       = {0xB5, 0x62, 0x06, 0x01, 0x03, 0x00, 0xF0, 0x04, 0x00, 0xFE, 0x17};
static const uint8_t enableNAV_PVT[]    = {0xB5, 0x62, 0x06, 0x01, 0x08, 0x00, 0x01, 0x07, 0x00, 0x01, 0x00, 0x00, 0x00, 0x00, 0x18, 0xE1};
static const uint8_t enableNAV_TIMELS[] = {0xB5, 0x62, 0x06, 0x01, 0x08, 0x00, 0x01, 0x26, 0x00, 0x01, 0x00, 0x00, 0x00, 0x00, 0x37, 0xBA};
static const uint8_t enableTIM_TP[]     = {0xB5, 0x62, 0x06, 0x01, 0x08, 0x00, 0x0D, 0x01, 0x00, 0x01, 0x00, 0x00, 0x00, 0x00, 0x1E, 0x17};
static const uint8_t enableMON_HW[]     = {0xB5, 0x62, 0x06, 0x01, 0x08, 0x00, 0x0A, 0x09, 0x00, 0x01, 0x00, 0x00, 0x00, 0x00, 0x23, 0x37};
static const uint8_t enableNAV_SAT[]    = {0xB5, 0x62, 0x06, 0x01, 0x08, 0x00, 0x01, 0x35, 0x00, 0x01, 0x00, 0x00, 0x00, 0x00, 0x46, 0x23};
#endif


/*
 * Some TASK variables like stack and task control block.
 */
static OS_STACK (DataStack, TASK_GNSS_DATA_STK_SIZE);
static OS_TCB   TCBData;

static TAL_COM_DCB      COMPort;
static TAL_COM_SETTINGS COMSettings;
static uint8_t          RxRingBuffer[1024];
static uint8_t          TxRingBuffer[256];

static gnss_time_t      GNSSTime;
static gnss_time_t      GNSSTimeLast;

static sat_info_t       SATInfo;

/*=======================================================================*/
/*  Definition of all local Procedures                                   */
/*=======================================================================*/

/*************************************************************************/
/*  Disable / Enable functionality by UBX protocol                       */
/*                                                                       */
/*  In    : none                                                         */
/*  Out   : none                                                         */
/*  Return: none                                                         */
/*************************************************************************/
static void DisableGGA (void)
{
   tal_COMSendBlock(&COMPort, (uint8_t*)disableGGA, sizeof(disableGGA));
}

static void DisableGLL (void)
{
   tal_COMSendBlock(&COMPort, (uint8_t*)disableGLL, sizeof(disableGLL));
}

static void DisableGSA (void)
{
   tal_COMSendBlock(&COMPort, (uint8_t*)disableGSA, sizeof(disableGSA));
}

static void DisableGSV (void)
{
   tal_COMSendBlock(&COMPort, (uint8_t*)disableGSV, sizeof(disableGSV));
}

static void DisableVTG (void)
{
   tal_COMSendBlock(&COMPort, (uint8_t*)disableVTG, sizeof(disableVTG));
}

static void DisableZDA (void)
{
   tal_COMSendBlock(&COMPort, (uint8_t*)disableZDA, sizeof(disableZDA));
}

#if (GNSS_DATA_USE_UBX_MODE >= 1)
static void DisableRMC (void)
{
   tal_COMSendBlock(&COMPort, (uint8_t*)disableRMC, sizeof(disableRMC));
}

static void EnableNAV_PVT (void)
{
   tal_COMSendBlock(&COMPort, (uint8_t*)enableNAV_PVT, sizeof(enableNAV_PVT));
}

static void EnableNAV_TIMELS (void)
{
   tal_COMSendBlock(&COMPort, (uint8_t*)enableNAV_TIMELS, sizeof(enableNAV_TIMELS));
}

static void EnableenableTIM_TP (void)
{
   tal_COMSendBlock(&COMPort, (uint8_t*)enableTIM_TP, sizeof(enableTIM_TP));
}

static void EnableenableMON_HW (void)
{
   tal_COMSendBlock(&COMPort, (uint8_t*)enableMON_HW, sizeof(enableMON_HW));
}

static void EnableenableNAV_SAT (void)
{
   tal_COMSendBlock(&COMPort, (uint8_t*)enableNAV_SAT, sizeof(enableNAV_SAT));
}
#endif


static func_t funcList[] =
{
   DisableGGA,
   DisableGLL,
   DisableGSA,
   DisableGSV,
   DisableVTG,
   DisableZDA,
#if (GNSS_DATA_USE_UBX_MODE >= 1)
   DisableRMC,
   EnableNAV_PVT,
   EnableNAV_TIMELS,
   EnableenableTIM_TP,
   EnableenableMON_HW,
   EnableenableNAV_SAT,
#endif
   NULL
};

#if (GNSS_DATA_USE_UBX_MODE == 0)
/*************************************************************************/
/*  hex2dez                                                              */
/*                                                                       */
/*  In    : ASCII hex value in the range 0..F                            */
/*  Out   : none                                                         */
/*  Return: dezimal value                                                */
/*************************************************************************/
static uint8_t hex2dez (char c)
{
   uint8_t x = 0;

   c = toupper(c);

   if      (c >= '0' && c <= '9')
   {
      x = c - '0';
   }
   else if (c >= 'A' && c <= 'F')
   {
      x = c - 'A' + 10;
   }

   return(x);
} /* hex2dez */

/*************************************************************************/
/*  NMEATestChecksumValid                                                */
/*                                                                       */
/*  In    : buffer                                                       */
/*  Out   : none                                                         */
/*  Return: true / false                                                 */
/*************************************************************************/
static bool NMEATestChecksumValid (char *buffer)
{
   bool    valid = false;
   char   *p;
   char   *e;
   uint8_t crc = 0;
   uint8_t x;

   p = strchr(buffer, '$');  // Start
   e = strchr(buffer, '*');  // End

   if ((p != NULL) && (e != NULL))
   {
      p++; /* Jump over "$" */
      while (*p != '*')
      {
         crc ^= *p++;
      }
      /*
       * Here p points to the checksum from the message, e.g. "*12"
       * Convert the ASCII, here 12 to 0x12
       */
      x  = hex2dez(p[1]) * 16;
      x |= hex2dez(p[2]);

      if (x == crc)
      {
         valid = true;
      }
   }

   if (false == valid)
   {
      __NOP();
   }

   return(valid);
} /* NMEATestChecksumValid */

/*************************************************************************/
/*  NMEAParseRMC                                                         */
/*                                                                       */
/*  In    : buffer                                                       */
/*  Out   : none                                                         */
/*  Return: none                                                         */
/*************************************************************************/
static void NMEAParseRMC (char *buffer)
{
   char     *p        = buffer;
   int       field    = 0;
   char      time[16] = {0};
   char      date[16] = {0};
   char      status   = 0;
   struct tm tm;

   /* $GNRMC,141245.00,A,xxxx.xxxxx,N,xxxxx.xxxxx,E,0.111,,050426,,,D*63 */
   /* Field:    1,     2,    3,     4,     5,     6, 7,  8,  9           */
   while ((p = strchr(p, ',')))
   {
      p++;
      field++;

      switch (field)
      {
         case 1: strncpy(time, p, 6); break;
         case 2: status = p[0];       break;
         case 9: strncpy(date, p, 6); break;
      }
   }

   /* Check if the RMC message is valid */
   if ('A' == status)
   {
      char tmp[3] = {0};
      memset(&tm, 0, sizeof(struct tm));

      tmp[0] = date[0]; tmp[1] = date[1]; tm.tm_mday = atoi(tmp);
      tmp[0] = date[2]; tmp[1] = date[3]; tm.tm_mon  = atoi(tmp) - 1;
      tmp[0] = date[4]; tmp[1] = date[5]; tm.tm_year = atoi(tmp) + 100;

      tmp[0] = time[0]; tmp[1] = time[1]; tm.tm_hour = atoi(tmp);
      tmp[0] = time[2]; tmp[1] = time[3]; tm.tm_min  = atoi(tmp);
      tmp[0] = time[4]; tmp[1] = time[5]; tm.tm_sec  = atoi(tmp);

      GNSSTime.valid = true;
      GNSSTime.day   = tm.tm_mday;
      GNSSTime.mon   = tm.tm_mon + 1;
      GNSSTime.year  = tm.tm_year - 100 + 2000;
      GNSSTime.hour  = tm.tm_hour;
      GNSSTime.min   = tm.tm_min;
      GNSSTime.sec   = tm.tm_sec;
      GNSSTime.utc   = mktime(&tm);

      GNSSTimeLast = GNSSTime;

      OS_SemaSignal(&DataSema);
   }

} /* NMEAParseRMC */

/*************************************************************************/
/*  NMEADecodeData                                                       */
/*                                                                       */
/*  In    : port, buffer                                                 */
/*  Out   : none                                                         */
/*  Return: none                                                         */
/*************************************************************************/
static void NMEADecodeData (TAL_COM_DCB *port, char *buffer)
{
   bool  dataValid;
   char *p;

   (void)port;

   dataValid = NMEATestChecksumValid(buffer);
   if (true == dataValid)
   {
      /*
       * Only the RMC messages are needed here.
       * That means if no RMC was detected here, then it must be
       * a different NMEA message, and the configuration must be changed.
       */
      p = buffer;

      /* Check for "$GPRMC" and "$GNRMC" */
      if (('R' == p[3]) && ('M' == p[4]) && ('C' == p[5]))
      {
         NMEAParseRMC(buffer);
      }

      //buffer[6] = 0;
      //term_printf("%s", buffer);
   }

} /* NMEADecodeData */

/*************************************************************************/
/*  NMEADataProcess                                                      */
/*                                                                       */
/*  In    : port, data                                                   */
/*  Out   : none                                                         */
/*  Return: none                                                         */
/*************************************************************************/
static void NMEADataProcess (TAL_COM_DCB *port, char data)
{
   static char          buffer[128];
   const  uint8_t       bufferSize = sizeof(buffer) - 2;
   static nmea_state_t  state = NMEA_IDLE;
   static uint8_t       index;

   switch(state)
   {
      case NMEA_IDLE:
      {
         /* Wait for NMEA "start" */
         if ('$' == data)
         {
            buffer[0] = data;
            index     = 1;
            state     = NMEA_DATA;
         }
         break;
      } /* NMEA_IDLE */

      case NMEA_DATA:
      {
         /* In case we have lost the snyc */
         if ('$' == data)   // Check for "start"
         {
            buffer[0] = data;
            index     = 1;
            state     = NMEA_DATA;
         }
         else
         {
            if (index < bufferSize)
            {
               if (0x0A == data) // Check for "end"
               {
                  buffer[index++] = data;
                  buffer[index]   = 0;
                  NMEADecodeData(port, buffer);
                  state = NMEA_IDLE;
               }
               else              // Data
               {
                  buffer[index++] = data;
               }
            }
         }
         break;
      }

      default:
      {
         /* Do nothing */
         break;
      }
   }

} /* NMEADataProcess */
#endif /* (GNSS_DATA_USE_UBX_MODE == 0) */

#if 0
/*************************************************************************/
/*  CalcChecksum                                                         */
/*                                                                       */
/*  The checksum algorithm used is the 8-Bit Fletcher Algorithm.         */
/*                                                                       */
/*  In    : buffer, size, CK_A, CK_B                                     */
/*  Out   : CK_A, CK_B                                                   */
/*  Return: none                                                         */
/*************************************************************************/
static void CalcChecksum (uint8_t *buffer, uint8_t size, uint8_t *CK_A, uint8_t *CK_B)
{
   uint8_t a = 0;
   uint8_t b = 0;

   for (uint8_t i = 0; i < size; i++)
   {
      a = a + buffer[i];
      b = b + a;
   }

   *CK_A = a;
   *CK_B = b;

} /* CalcChecksum */
#endif

/*************************************************************************/
/*  DecodePVT                                                            */
/*                                                                       */
/*  Decodes the NAV-PVT payload.                                         */
/*                                                                       */
/*  In    : buffer                                                       */
/*  Out   : none                                                         */
/*  Return: none                                                         */
/*************************************************************************/
static void DecodePVT (uint8_t *buffer)
{
   ubx_nav_pvt_t *pvt = (ubx_nav_pvt_t *)buffer;   /*lint !e826*/
   struct tm      tm;

   /* Decode date time only if valid */
   if (PVT_VALID_DATA_TIME == (pvt->valid & PVT_VALID_DATA_TIME))
   {
      memset(&tm, 0, sizeof(struct tm));

      tm.tm_year = pvt->year - 1900;
      tm.tm_mon  = pvt->month - 1;
      tm.tm_mday = pvt->day;

      tm.tm_hour = pvt->hour;
      tm.tm_min  = pvt->min;
      tm.tm_sec  = pvt->sec;

      GNSSTime.valid = true;
      GNSSTime.day   = pvt->day;
      GNSSTime.mon   = pvt->month;
      GNSSTime.year  = pvt->year;
      GNSSTime.hour  = pvt->hour;
      GNSSTime.min   = pvt->min;
      GNSSTime.sec   = pvt->sec;
      GNSSTime.utc   = mktime(&tm);

      GNSSTimeLast = GNSSTime;

      SATInfo.tAcc     = pvt->tAcc;
      SATInfo.diffSoln = (pvt->flags & PVT_FLAGS_diffSoln) ? true : false;
      SATInfo.fixType  = pvt->fixType;
      SATInfo.numSV    = pvt->numSV;
      SATInfo.pDOP     = pvt->pDOP;
   }

} /* DecodePVT */

/*************************************************************************/
/*  DecodeTIMELS                                                         */
/*                                                                       */
/*  Decodes the NAV-TIMELS payload.                                      */
/*                                                                       */
/*  In    : buffer                                                       */
/*  Out   : none                                                         */
/*  Return: none                                                         */
/*************************************************************************/
static void DecodeTIMELS (uint8_t *buffer)
{
   ubx_nav_timels_t *timels = (ubx_nav_timels_t *)buffer;   /*lint !e826*/

   SATInfo.srcOfCurrLs = timels->srcOfCurrLs;
   SATInfo.currLs      = timels->currLs;
   SATInfo.validCurrLs = (timels->valid & TIMELS_VALID_validCurrLs) ? true : false;

} /* DecodeTIMELS */

/*************************************************************************/
/*  DecodeTP                                                             */
/*                                                                       */
/*  Decodes the TIM-TP payload.                                          */
/*                                                                       */
/*  In    : buffer                                                       */
/*  Out   : none                                                         */
/*  Return: none                                                         */
/*************************************************************************/
static void DecodeTP (uint8_t *buffer)
{
   ubx_tim_tp_t *tp = (ubx_tim_tp_t *)buffer;   /*lint !e826*/

   _qErrNextNs = tp->qErr / 1000;

} /* DecodeTP */

/*************************************************************************/
/*  DecodeHW                                                             */
/*                                                                       */
/*  Decodes the MON-HW payload.                                          */
/*                                                                       */
/*  In    : buffer                                                       */
/*  Out   : none                                                         */
/*  Return: none                                                         */
/*************************************************************************/
static void DecodeHW (uint8_t *buffer)
{
   ubx_mon_hw_t *hw = (ubx_mon_hw_t *)buffer;   /*lint !e826*/

   SATInfo.noisePerMS    = hw->noisePerMS;
   SATInfo.agcCnt        = (uint16_t)(hw->agcCnt * 100) / 8192;
   SATInfo.aStatus       = hw->aStatus;
   SATInfo.flags         = hw->flags;
   SATInfo.cwSuppression = hw->cwSuppression;

} /* DecodeHW */

/*************************************************************************/
/*  DecodeSAT                                                            */
/*                                                                       */
/*  Decodes the NAV-SAT payload.                                         */
/*                                                                       */
/*  In    : buffer                                                       */
/*  Out   : none                                                         */
/*  Return: none                                                         */
/*************************************************************************/
static void DecodeSAT (uint8_t *buffer)
{
   ubx_nav_sat_header_t *header = (ubx_nav_sat_header_t *)buffer; /*lint !e826*/
   ubx_nav_sat_sv_t     *sv     = (ubx_nav_sat_sv_t *)&buffer[sizeof(ubx_nav_sat_header_t)]; /*lint !e826*/

   uint16_t sumGPS = 0, sumGal = 0, sumGlo = 0;
   uint16_t countGPS = 0, countGal = 0, countGlo = 0;
   uint16_t divider = 0;

   for (uint16_t i = 0; i < header->numSvs; i++)
   {
      if (sv[i].flags & NAV_SAT_FLAGS_IN_USED)
      {
         if      (sv[i].gnssId == 0) { sumGPS += sv[i].cno; countGPS++; }
         else if (sv[i].gnssId == 2) { sumGal += sv[i].cno; countGal++; }
         else if (sv[i].gnssId == 6) { sumGlo += sv[i].cno; countGlo++; }
      }   
   }

   SATInfo.avgCNOGps     = 0.0F;
   SATInfo.avgCNOGalileo = 0.0F;
   SATInfo.avgCNOGlonass = 0.0F;
   SATInfo.avgCNOGlobal  = 0.0F;

   divider = 0;
   if (countGPS != 0) { SATInfo.avgCNOGps     = (float)sumGPS / countGPS; divider++; }
   if (countGal != 0) { SATInfo.avgCNOGalileo = (float)sumGal / countGal; divider++; }
   if (countGlo != 0) { SATInfo.avgCNOGlonass = (float)sumGlo / countGlo; divider++; }

   if (divider != 0)
   {
      SATInfo.avgCNOGlobal = (SATInfo.avgCNOGps     + 
                              SATInfo.avgCNOGalileo + 
                              SATInfo.avgCNOGlonass) / divider;
   }   
   
} /* DecodeSAT */

/*************************************************************************/
/*  DecodeData                                                           */
/*                                                                       */
/*  In    : port, class, id, length, buffer                              */
/*  Out   : none                                                         */
/*  Return: 1 = ACK / -1 = NAK / 0 = otherwise                           */
/*************************************************************************/
static int DecodeData (TAL_COM_DCB *port, uint8_t class, uint8_t id, uint16_t length, uint8_t *buffer)
{
   int ack = 0;

   (void)port;

   /* NAV-PVT */
   if      ((0x01 == class) && (0x07 == id) && (92 == length))
   {
      DecodePVT(buffer);
   }
   /* NAV-TIMELS */
   else if ((0x01 == class) && (0x26 == id) && (24 == length))
   {
      DecodeTIMELS(buffer);
   }
   /* TIM-TP */
   else if ((0x0D == class) && (0x01 == id) && (16 == length))
   {
      DecodeTP(buffer);
   }
   /* MON-HW */
   else if ((0x0A == class) && (0x09 == id) && (60 == length))
   {
      DecodeHW(buffer);
   }
   /* NAV-SAT */
   else if ((0x01 == class) && (0x35 == id))
   {
      DecodeSAT(buffer);
   }
   /* ACK-ACK */
   else if ((0x05 == class) && (0x01 == id) && (2 == length))
   {
      ack = 1;
   }
   /* ACK-NAK */
   else if ((0x05 == class) && (0x00 == id) && (2 == length))
   {
      ack = -1;
   }

   return(ack);
} /* DecodeData */

/*************************************************************************/
/*  DataProcess                                                          */
/*                                                                       */
/*  In    : port, data                                                   */
/*  Out   : none                                                         */
/*  Return: 1 = ACK / -1 = NAK / 0 = otherwise                           */
/*************************************************************************/
static int DataProcess (TAL_COM_DCB *port, uint8_t data)
{
   static uint8_t       buffer[1024];
   const  uint16_t      bufferSize = sizeof(buffer) - 1;
   static uint16_t      index;
   static uint16_t      length;
   static uint16_t      payloadSize;
   static uint8_t       class, id, l1, l2, ck_a, ck_b, msg_ck_a, msg_ck_b;
   static ubx_state_t   state = UBX_SYNC_1;
   int                  ack = 0;

   (void)port;

   switch(state)
   {
      case UBX_SYNC_1:
      {
         if (0xB5 == data)
         {
            state = UBX_SYNC_2;
         }
         break;
      } /* UBX_SYNC_1 */

      case UBX_SYNC_2:
      {
         ck_a  = 0;
         ck_b  = 0;

         if (0x62 == data)
         {
            state = UBX_CLASS;
         }
         else
         {
            /* Invalid sync 2 */
            state = UBX_SYNC_1;
         }
         break;
      } /* UBX_SYNC_2 */

      case UBX_CLASS:
      {
         ck_a = ck_a + data;
         ck_b = ck_b + ck_a;

         class = data;
         state = UBX_ID;
         break;
      } /* UBX_CLASS */

      case UBX_ID:
      {
         ck_a = ck_a + data;
         ck_b = ck_b + ck_a;

         id    = data;
         state = UBX_LENGTH_1;
         break;
      } /* UBX_ID */

      case UBX_LENGTH_1:
      {
         ck_a = ck_a + data;
         ck_b = ck_b + ck_a;

         l1    = data;
         state = UBX_LENGTH_2;
         break;
      } /* UBX_ID */

      case UBX_LENGTH_2:
      {
         ck_a = ck_a + data;
         ck_b = ck_b + ck_a;

         l2          = data;
         state       = UBX_PAYLOAD;
         index       = 0;
         payloadSize = 0;

         length  = l2;
         length  = (uint16_t)(length << 8);
         length |= l1;

         if (length > bufferSize)
         {
            /* Error */
            state = UBX_SYNC_1;
         }

         if (0 == length)
         {
            state = UBX_CK_A;
         }
         break;
      } /* UBX_LENGTH_2 */

      case UBX_PAYLOAD:
      {
         ck_a = ck_a + data;
         ck_b = ck_b + ck_a;

         if (index < bufferSize)
         {
            buffer[index] = data;
            index++;

            payloadSize++;
            if (length == payloadSize)
            {
               state = UBX_CK_A;
            }
         }
         else
         {
            /* Error */
            state = UBX_SYNC_1;
         }
         break;
      } /* UBX_PAYLOAD */

      case UBX_CK_A:
      {
         msg_ck_a = data;
         state    = UBX_CK_B;
         break;
      } /* UBX_CK_A */

      case UBX_CK_B:
      {
         msg_ck_b = data;

         if ((ck_a == msg_ck_a) && (ck_b == msg_ck_b))
         {
            ack = DecodeData(port, class, id, length, buffer);
         }

         state = UBX_SYNC_1;
         break;
      } /* UBX_CK_B */

      default:
      {
         /* Do nothing */
         break;
      }
   }

   return(ack);
} /* DataProcess */

/*************************************************************************/
/*  DataTask                                                             */
/*                                                                       */
/*  This is the GNSS-Data task.                                          */
/*                                                                       */
/*  In    : task parameter                                               */
/*  Out   : none                                                         */
/*  Return: never                                                        */
/*************************************************************************/
static void DataTask (void *p)
{
   TAL_RESULT    res;
   TAL_COM_DCB *pPort = (TAL_COM_DCB *)p;
   uint8_t       data;

   /*
    * Setup mode first.
    *
    * After a reset, the u-blox module is in NMEA mode. However,
    * the NMEA data is completely ignored here, and only the data
    * from the u-blox protocol is considered.
    */

   /* Wait for the first '$' */

   term_printf("GNSS wait for first NMEA message...\r\n");

   while (1)
   {
      res = tal_COMReceiveCharWait(pPort, &data, 100);
      if (TAL_OK == res)
      {
         if ('$' == data)
         {
            break;
         }
      }
      else
      {
         if( (TAL_ERR_COM_OVERFLOW       == res) ||
             (TAL_ERR_COM_OVERFLOW_EMPTY == res) )
         {
            tal_COMClearOverflow(pPort);
         }
      } /* end if (TAL_OK == res) */
   } /* end while (1) */

   /* Send the first config command */
   int     ack;
   func_t *func = funcList;

   term_printf("GNSS config start\r\n");

   (*func)();

   /* Wait for the acknowledgement and send the next one */
   while (1)
   {
      res = tal_COMReceiveCharWait(pPort, &data, 100);
      if (TAL_OK == res)
      {
         ack = DataProcess(pPort, data);
         if (ack != 0)
         {
            if ( 1 == ack) term_printf("+");
            if (-1 == ack) term_printf("-");

            /* Send next command is available */
            func++;
            if (*func != NULL)
            {
               (*func)();
            }
            else
            {
               break;
            }
         }
      }
      else
      {
         if( (TAL_ERR_COM_OVERFLOW       == res) ||
             (TAL_ERR_COM_OVERFLOW_EMPTY == res) )
         {
            tal_COMClearOverflow(pPort);
         }
      } /* end if (TAL_OK == res) */
   } /* end while (1) */

   term_printf("\r\nGNSS config done\r\n");

   /*******************************************************************/

   /*
    * DATA mode has now been reached.
    */

   while (1)
   {
      res = tal_COMReceiveCharWait(pPort, &data, 100);
      if (TAL_OK == res)
      {
         #if (GNSS_DATA_USE_UBX_MODE >= 1)
            DataProcess(pPort, data);
         #else
            NMEADataProcess(pPort, data);
         #endif
      }
      else
      {
         if( (TAL_ERR_COM_OVERFLOW       == res) ||
             (TAL_ERR_COM_OVERFLOW_EMPTY == res) )
         {
            tal_COMClearOverflow(pPort);
         }
      } /* end if (TAL_OK == res) */

   } /* end while (1) */

} /* DataTask */

/*=======================================================================*/
/*  All code exported                                                    */
/*=======================================================================*/

/*************************************************************************/
/*  gnss_DataStart                                                       */
/*                                                                       */
/*  In    : none                                                         */
/*  Out   : none                                                         */
/*  Return: none                                                         */
/*************************************************************************/
void gnss_DataStart (void)
{
   TAL_RESULT Error;
   static bool StartDone = false;

   if (false == StartDone)
   {
      gpio_pin_config_t config = { kGPIO_DigitalOutput, 1 };

      /* Enable clock and init GPIO1 */
      CLOCK_EnableClock(kCLOCK_Gpio1);
      GPIO_PinInit(GPIO1, 3, &config);

      /* Reset GNSS modul */
      GPIO_PinWrite(GPIO1, 3, 0);   /* Set RESET pin to low */
      OS_TimeDly(100);              /* Wait 100ms */
      GPIO_PinWrite(GPIO1, 3, 1);   /* Set RESET pin to high */

      /* Init the Device Control Block */
      tal_COMInitDCB(&COMPort, TAL_COM_PORT_6);

      /* Set Rx and Tx ring buffer */
      tal_COMSetRingBuffer(&COMPort, TAL_COM_BUFFER_RX, RxRingBuffer, sizeof(RxRingBuffer));
      tal_COMSetRingBuffer(&COMPort, TAL_COM_BUFFER_TX, TxRingBuffer, sizeof(TxRingBuffer));

      /* Prepare communication settings */
      COMSettings.dBaudrate = 115200;
      COMSettings.eLength   = TAL_COM_LENGTH_8;
      COMSettings.eParity   = TAL_COM_PARITY_NONE;
      COMSettings.eStop     = TAL_COM_STOP_1_0;

      /* Now, the port can be opened */
      Error = tal_COMOpen(&COMPort, &COMSettings);
      if (TAL_OK == Error)
      {
         StartDone      = true;
         GNSSTime.valid = false;

         memset(&SATInfo, 0x00, sizeof(SATInfo));

         /* Create the GNSS-Data task */
         OS_TaskCreate(&TCBData, DataTask, &COMPort, TASK_GNSS_DATA_PRIORITY,
                    DataStack, sizeof(DataStack),
                    "GNSS-Data");
      }
   }

} /* gnss_DataStart */

/*************************************************************************/
/*  gnss_DataInvalidateTime                                              */
/*                                                                       */
/*  Attention: This function is called from inside an interrupt context. */
/*                                                                       */
/*  In    : none                                                         */
/*  Out   : none                                                         */
/*  Return: none                                                         */
/*************************************************************************/
void gnss_DataInvalidateTime (void)
{
   GNSSTime.valid = false;

} /* gnss_DataInvalidateTime */

/*************************************************************************/
/*  gnss_DataGetUTC                                                      */
/*                                                                       */
/*  In    : none                                                         */
/*  Out   : none                                                         */
/*  Return: -1 if not valid                                              */
/*************************************************************************/
int64_t gnss_DataGetUTC (void)
{
   int64_t time;

   if (true == GNSSTime.valid)
   {
      time = GNSSTime.utc;
   }
   else
   {
      time = -1;
   }

   return(time);
} /* gnss_DataGetUTC */

/*************************************************************************/
/*  gnss_DataGetUTCLast                                                  */
/*                                                                       */
/*  In    : none                                                         */
/*  Out   : none                                                         */
/*  Return: last UTC time                                                */
/*************************************************************************/
int64_t gnss_DataGetUTCLast (void)
{
   return(GNSSTimeLast.utc);
} /* gnss_DataGetUTCLast */

/*************************************************************************/
/*  gnss_DataGetSatInfo                                                  */
/*                                                                       */
/*  In    : info                                                         */
/*  Out   : info                                                         */
/*  Return: none                                                         */
/*************************************************************************/
void gnss_DataGetSatInfo (sat_info_t *info)
{
   if (info != NULL)
   {
      memcpy(info, &SATInfo, sizeof(sat_info_t));
   }

} /* gnss_DataGetSatInfo */

/*** EOF ***/

