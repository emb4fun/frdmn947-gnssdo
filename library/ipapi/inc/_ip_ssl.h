/**************************************************************************
*  Copyright (c) 2024-2026 by Michael Fischer (www.emb4fun.de).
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
#if !defined(__IP_SSL_H__)
#define __IP_SSL_H__

/**************************************************************************
*  Includes
**************************************************************************/
#include <stdint.h>
#include "ip_default.h"

#if (IP_DEFAULT_OPT_SSL >= 1)

#include "lwip/sockets.h"

#include "mbedtls/net_sockets.h"
#include "mbedtls/entropy.h"
#include "mbedtls/ctr_drbg.h"
#include "mbedtls/x509_crt.h"
#include "mbedtls/ssl.h"

/**************************************************************************
*  Global Definitions
**************************************************************************/

typedef struct _ssl_sock_
{
   int                        sock;
   mbedtls_entropy_context    entropy;
   mbedtls_ctr_drbg_context   ctr_drbg;
   mbedtls_x509_crt           cacert;
   mbedtls_ssl_config         conf;
   mbedtls_ssl_context        ssl;
} ssl_sock_t;

/**************************************************************************
*  Macro Definitions
**************************************************************************/

/**************************************************************************
*  Functions Definitions
**************************************************************************/

ssl_sock_t *IP_SSL_socket (unsigned char *crtpem, size_t crtpemlen);
void        IP_SSL_closesocket (ssl_sock_t *sock);
int         IP_SSL_connect (ssl_sock_t *sock, const struct sockaddr *addr, socklen_t addrlen, char *servername);
int         IP_SSL_write (ssl_sock_t *sock, const unsigned char *buf, size_t len);
int         IP_SSL_read (ssl_sock_t *sock, const unsigned char *buf, size_t len);

#endif /* (IP_DEFAULT_OPT_SSL >= 1) */
#endif /* !__IP_SSL_H__ */

/*** EOF ***/
