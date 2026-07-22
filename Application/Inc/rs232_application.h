/*
 * rs232_application.h
 *
 *  Created on: Nov 10, 2021
 *      Author: BACHPHI
 */

#ifndef INC_RS232_APPLICATION_H_
#define INC_RS232_APPLICATION_H_

#include "main.h"
#include "stm32f4xx_hal.h"
#include <stdio.h>
#include <stdlib.h>

#define MAIN_BUF_SIZE 0x80   //128 byte
#define RES_PACKET_SIZE 0x40   //64 byte

#define TRUE	(uint8_t) 1
#define FALSE	(uint8_t) 0

#define APP_NO_ERROR                     ((uint8_t)0x00)
#define APP_ERROR                        ((uint8_t)0x01)
#define TLR_S_OK                         ((uint8_t)0x00)
#define TLR_S_ERROR                      ((uint8_t)0x01)
#define TLR_CHECKSUM_OK                  ((uint8_t)0x00)
#define TLR_CHECKSUM_ERROR               ((uint8_t)0x01)
#define TLR_E_OUTOFMEMORY                ((uint8_t)0xff)

#define DATA_ERROR_CODE					 (uint8_t) 0x15
#define DATA_OK_CODE					 (uint8_t) 0x06

#define UART2_RX_TIMEOUT (uint32_t)200
typedef uint8_t              TLR_UINT8;
typedef TLR_UINT8            TLR_RESULT;


uint8_t App_processCMD(uint8_t Rx_pkt[], uint8_t Rx_pkt_len, uint8_t* Tx_ptr, uint8_t* TxPkt_len);

uint8_t Check_checksum(uint8_t* Rx_pkt, uint8_t Rx_pkt_len);

uint8_t Parse_cmd(uint8_t Rx_pkt[], uint8_t* Tx_ptr, uint8_t* TxPkt_len);

uint8_t Update_param(void);

uint8_t Create_Checksum(uint8_t* Pkt, uint8_t PktLen);

uint8_t CheckAndProcessCmd(void);

void Moving_Average_Init(FilterTypeDef* filter_struct, int windowLength);

double Moving_Average_Compute(double raw_data, FilterTypeDef* filter_struct, int windowLength);

#ifdef __cplusplus
  extern "C" {

  }
#endif  /* _cplusplus */

#endif /* INC_RS232_APPLICATION_H_ */
