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
#define __IP_SNTP_C__

/*=======================================================================*/
/*  Include                                                              */
/*=======================================================================*/
#include <string.h>
#include <stdlib.h>
#include "tal.h"
#include "ipstack.h"

#if (IP_DEFAULT_OPT_SSL >= 1)

/*lint -save -e801*/

/*=======================================================================*/
/*  All Structures and Common Constants                                  */
/*=======================================================================*/

/*
 * End macro
 */
#define GOTO_END(_a)    { rc = _a; goto end; }

/*=======================================================================*/
/*  Definition of all local Data                                         */
/*=======================================================================*/

/*=======================================================================*/
/*  Definition of all local Procedures                                   */
/*=======================================================================*/

/*=======================================================================*/
/*  All code exported                                                    */
/*=======================================================================*/

/*************************************************************************/
/*  IP_SSL_socket                                                        */
/*                                                                       */
/*  In    : crtpem, crtpemlen                                            */
/*  Out   : none                                                         */
/*  Return: ssl_sock                                                     */
/*************************************************************************/
ssl_sock_t *IP_SSL_socket (unsigned char *crtpem, size_t crtpemlen)
{
   int         rc = 0;
   const char *pers = "sslsocket";
   ssl_sock_t *sock;
   
   sock = mbedtls_calloc(1, sizeof(ssl_sock_t));
   if (NULL == sock) GOTO_END(-1);

   /*
    * Initialize the RNG and the session data
    */
   sock->sock = SOCKET_ERROR;
   mbedtls_entropy_init(&sock->entropy);   
   mbedtls_ctr_drbg_init(&sock->ctr_drbg);
   mbedtls_x509_crt_init(&sock->cacert);
   mbedtls_ssl_config_init(&sock->conf);
   mbedtls_ssl_init(&sock->ssl);

   rc = mbedtls_ctr_drbg_seed(&sock->ctr_drbg, mbedtls_entropy_func, &sock->entropy,
                              (const unsigned char *)pers, strlen(pers));
   if (rc != 0) GOTO_END(-2);
   
   /*
    * Initialize the certificate to use for this socket
    */
   rc = mbedtls_x509_crt_parse(&sock->cacert, crtpem, crtpemlen);
   if (rc != 0) GOTO_END(-3);
   
   /*
    * Create socket
    */
   sock->sock = socket(AF_INET, SOCK_STREAM, 0);
   if (SOCKET_ERROR == sock->sock) GOTO_END(-4);
   
end:

   if (sock != NULL)
   {
      /* Check for an error */
      if (rc != 0)
      {
         if (sock->sock != SOCKET_ERROR)
         {
            closesocket(sock->sock);
         }

         mbedtls_ssl_free(&sock->ssl);
         mbedtls_ssl_config_free(&sock->conf);
         mbedtls_x509_crt_free(&sock->cacert);
         mbedtls_ctr_drbg_free(&sock->ctr_drbg);
         mbedtls_entropy_free(&sock->entropy);
      
         mbedtls_free(sock);
         sock = NULL;
      }         
   }

   return(sock);
} /* IP_SSL_socket */

/*************************************************************************/
/*  IP_SSL_closesocket                                                   */
/*                                                                       */
/*  In    : sock                                                         */
/*  Out   : none                                                         */
/*  Return: none                                                         */
/*************************************************************************/
void IP_SSL_closesocket (ssl_sock_t *sock)
{
   if (sock != NULL)
   {
      mbedtls_ssl_close_notify(&sock->ssl);
      closesocket(sock->sock);

      mbedtls_x509_crt_free(&sock->cacert);
      mbedtls_ssl_free(&sock->ssl);
      mbedtls_ssl_config_free(&sock->conf);
      mbedtls_ctr_drbg_free(&sock->ctr_drbg);
      mbedtls_entropy_free(&sock->entropy);
   
      mbedtls_free(sock);
   }

} /* IP_SSL_closesocket */

/*************************************************************************/
/*  IP_SSL_connect                                                       */
/*                                                                       */
/*  In    : sock, addr, addrlen, servername                              */
/*  Out   : none                                                         */
/*  Return: rc                                                           */
/*************************************************************************/
int IP_SSL_connect (ssl_sock_t *sock, const struct sockaddr *addr, socklen_t addrlen, char *servername)
{
   int rc;

   /*
    * Start the connection
    */
   rc = connect(sock->sock, (struct sockaddr*)addr, addrlen);
   if (rc != 0) GOTO_END(-1);

   /*
    * Setup stuff
    */
   rc = mbedtls_ssl_config_defaults(&sock->conf,
                                    MBEDTLS_SSL_IS_CLIENT,
                                    MBEDTLS_SSL_TRANSPORT_STREAM,
                                    MBEDTLS_SSL_PRESET_DEFAULT);
   if (rc != 0) GOTO_END(-2);

   /* 
    * OPTIONAL is not optimal for security,
    * but makes interop easier in this simplified example 
    */
   mbedtls_ssl_conf_authmode(&sock->conf, MBEDTLS_SSL_VERIFY_OPTIONAL);
   mbedtls_ssl_conf_ca_chain(&sock->conf, &sock->cacert, NULL);
   mbedtls_ssl_conf_rng(&sock->conf, mbedtls_ctr_drbg_random, &sock->ctr_drbg);

   rc = mbedtls_ssl_setup(&sock->ssl, &sock->conf);
   if (rc != 0) GOTO_END(-3);
   
   rc = mbedtls_ssl_set_hostname(&sock->ssl, servername);
   if (rc != 0) GOTO_END(-4);
   
   mbedtls_ssl_set_bio(&sock->ssl, (void*)sock->sock, mbedtls_net_send, mbedtls_net_recv, NULL);
   
   /*
    * Handshake
    */
   while ((rc = mbedtls_ssl_handshake(&sock->ssl)) != 0) 
   {
      if ((rc != MBEDTLS_ERR_SSL_WANT_READ) && (rc != MBEDTLS_ERR_SSL_WANT_WRITE)) GOTO_END(-5);
   }
   
   /*
    * Verify the server certificate
    */
   rc = (int)mbedtls_ssl_get_verify_result(&sock->ssl);
   if (rc != 0) GOTO_END(-6);
   
end:

   return(rc);
} /* IP_SSL_connect */

/*************************************************************************/
/*  IP_SSL_write                                                         */
/*                                                                       */
/*  In    : sock, buf, len                                               */
/*  Out   : none                                                         */
/*  Return: rc                                                           */
/*************************************************************************/
int IP_SSL_write (ssl_sock_t *sock, const unsigned char *buf, size_t len)
{
   int rc;

   while ((rc = mbedtls_ssl_write(&sock->ssl, buf, len)) <= 0) 
   {
      if ((rc != MBEDTLS_ERR_SSL_WANT_READ) && (rc != MBEDTLS_ERR_SSL_WANT_WRITE)) 
      {
         break;
      }
   }
   
   return(rc);
} /* IP_SSL_write */

/*************************************************************************/
/*  IP_SSL_read                                                          */
/*                                                                       */
/*  In    : ssl_sock, buf, len                                           */
/*  Out   : none                                                         */
/*  Return: rc                                                           */
/*************************************************************************/
int IP_SSL_read (ssl_sock_t *sock, const unsigned char *buf, size_t len)
{
   int rc;
   
   rc = mbedtls_ssl_read(&sock->ssl, (unsigned char *)buf, len);
   
   return(rc);
} /* IP_SSL_read */

/*lint -restore*/

#endif /* (IP_DEFAULT_OPT_SSL >= 1) */

/*** EOF ***/
