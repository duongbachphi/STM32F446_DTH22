/*
 * rs232_application.c
 *
 *  Created on: Nov 10, 2021
 *      Author: BACHPHI
 */

#include "rs232_application.h"
#include <math.h>
#include <stdio.h>
#include <stdlib.h>

extern uint8_t uart2_Rx_data[6];
extern uint8_t uart2_Rx_data_t[6];
extern uint8_t uart2_data[1];
extern uint8_t uart2_rx_data_cnt;
extern uint8_t uart2_rx_data_no_of_byte;
extern uint32_t uart2_rx_tickstart;
extern uint8_t Flag_UART2_Signal;
extern UART_HandleTypeDef huart2;
extern uint8_t Tx_len;
extern uint8_t uart2_Tx_data[49];

extern UART_HandleTypeDef huart3;
extern uint8_t Flag_UART3_Signal;
extern uint8_t uart3_Rx_data[5];
extern uint8_t uart3_data[1];
extern uint8_t uart3_rx_data_cnt;
extern uint8_t uart3_rx_data_no_of_byte;
extern uint8_t uart3_rx_start_receive_flag;
extern uint32_t uart3_rx_tickstart;

uint8_t pbtempbuff[MAIN_BUF_SIZE];
HAL_StatusTypeDef huart2State = HAL_OK;


uint8_t rawCsrpkt[RES_PACKET_SIZE];
uint8_t csrData[RES_PACKET_SIZE];

//MA filter variable
extern FilterTypeDef DelPwrFilterStruct  ;
extern FilterTypeDef SetPwrFilterStruct  ;
extern FilterTypeDef DcVoltFilterStruct  ;
extern FilterTypeDef DcCurrFilterStruct  ;
extern FilterTypeDef FreqFilterStruct    ;
extern FilterTypeDef IcmLevelFilterStruct;
extern FilterTypeDef RfPhaseFilterStruct ;
extern int DelPwrFilterWindow   ;
extern int SetPwrFilterWindow   ;
extern int DcVoltFilterWindow   ;
extern int DcCurrFilterWindow   ;
extern int FreqFilterWindow     ;
extern int IcmLevelFilterWindow ;
extern int RfPhaseFilterWindow  ;
double DelPwrFiltered = 0.0;
double SetPwrFiltered = 0.0;
double DcVoltFiltered = 0.0;
double DcCurrFiltered = 0.0;
double FreqFiltered = 0.0;
double IcmLevelFiltered = 0.0;
double RfPhaseFiltered = 0.0;

//==================================================
// Protocol to connect with FPGA
//==================================================
uint8_t aTxWrite_Led[4] = {0x70, 0x00, 0x00, 0x00};
uint8_t aTxRead_Led[4] = {0x71, 0x00, 0x00, 0x00};


uint8_t aTxWrite_Vpon[4] = {0x70, 0x01, 0x00, 0x00};
uint8_t aTxRead_Vpon[4] = {0x71, 0x01, 0x00, 0x00};


uint8_t aTxWrite_Vpoz[4] = {0x70, 0x02, 0x00, 0x00};
uint8_t aTxRead_Vpoz[4] = {0x71, 0x02, 0x00, 0x00};


uint8_t aTxWrite_Vspz[4] = {0x70, 0x04, 0x00, 0x00};
uint8_t aTxRead_Vspz[4] = {0x71, 0x04, 0x00, 0x00};


uint8_t aTxWrite_Pulz[4] = {0x70, 0x08, 0x00, 0x00};
uint8_t aTxRead_Pulz[4] = {0x71, 0x08, 0x00, 0x00};


uint8_t aTxRead_DelPow[4] = {0x71, 0x10, 0x00, 0x00};

uint8_t aTxRead_SetPow[4] = {0x71, 0x14, 0x00, 0x00};

uint8_t aTxRead_DcVol[4] = {0x71, 0x18, 0x00, 0x00};

uint8_t aTxRead_DcCur[4] = {0x71, 0x1c, 0x00, 0x00};

uint8_t aTxRead_Freq[4] = {0x71, 0x20, 0x00, 0x00};

uint8_t aTxRead_Phase[4] = {0x71, 0x24, 0x00, 0x00};

uint8_t aTxRead_RfVol[4] = {0x71, 0x28, 0x00, 0x00};

uint8_t aTxRead_RfCur[4] = {0x71, 0x2c, 0x00, 0x00};

uint8_t aTxRead_RpIpm[4] = {0x71, 0x30, 0x00, 0x00};

uint8_t aTxRead_IpIpm[4] = {0x71, 0x34, 0x00, 0x00};

uint8_t aTxRead_Qfr[4] = {0x71, 0x38, 0x00, 0x00};

uint8_t aTxRead_RunMod[4] = {0x71, 0x3c, 0x00, 0x00};

uint8_t aTxRead_Interlock[4] = {0x71, 0x3d, 0x00, 0x00};

uint8_t aTxRead_IcmLevel[4] = {0x71, 0x40, 0x00, 0x00};

uint8_t aTxRead_IcmFull[4] = {0x71, 0x42, 0x00, 0x00};
//==================================================

uint8_t timer_value = 1;

//==================================================
int delPwr_fo = 0;
int setPwr_fo = 0;
float dcVol_fo = 0;
float dcCur_fo = 0;
int freq_fo = 0;
int icmLevel_fo = 0;
int icmFull_fo = 0;
float rfPhase_fo = 0;
float rfVolt_fo = 0;
float rfCurr_fo = 0;
float impR_fo = 0;
float impX_fo = 0;
float qfr_fo = 0;

uint8_t App_processCMD(uint8_t Rx_pkt[], uint8_t Rx_pkt_len, uint8_t* Tx_ptr, uint8_t* TxPkt_len)
{
	/* return value of function */
	uint8_t tResult = TLR_S_OK;
	uint8_t checksumCsr;
	uint8_t data_index, idx;

	tResult = Check_checksum(Rx_pkt, Rx_pkt_len);

	if (TLR_CHECKSUM_OK == tResult)
	{
		Parse_cmd(Rx_pkt, Tx_ptr, TxPkt_len);
	}
	else
	{
		data_index = 0;
		rawCsrpkt[data_index++] = Rx_pkt[0];
		rawCsrpkt[data_index++] = DATA_ERROR_CODE;
		checksumCsr = Create_Checksum(rawCsrpkt,data_index);
		rawCsrpkt[data_index++] = checksumCsr;

		for (idx = 0; idx < data_index; idx++)
		{
			Tx_ptr[idx] = rawCsrpkt[idx];
		}
		*TxPkt_len = data_index;
		//Error in transmission
		tResult = TLR_S_ERROR;
	}
	return tResult;
}

uint8_t Check_checksum(uint8_t* Rx_pkt, uint8_t Rx_pkt_len)
{
	uint8_t idx;
	uint8_t res_xor = 0x00;

	/* return value of function */
	uint8_t tResult = TLR_CHECKSUM_OK;
	for (idx = 0; idx < Rx_pkt_len-1; idx++)
	{
		res_xor = res_xor ^ Rx_pkt[idx];
	}

	if ((res_xor == Rx_pkt[Rx_pkt_len-1]))
	{
		tResult = TLR_CHECKSUM_OK;
	}
	else
	{
		tResult = TLR_CHECKSUM_ERROR ;
	}
	return tResult;
}

uint8_t Parse_cmd(uint8_t Rx_pkt[], uint8_t* Tx_ptr, uint8_t* TxPkt_len)
{
	uint8_t tResult = TLR_S_OK;
	uint8_t checksumCsr;
	uint8_t data_index, idx;

	uint8_t currCmd;
	uint8_t currLen;

	if((Rx_pkt[0] == 0x01) || (Rx_pkt[0] == 0x02) || (Rx_pkt[0] == 0x04)
			|| (Rx_pkt[0] == 0x08) || (Rx_pkt[0] == 0x7f))              // set values: pass information from user to FPGA
	{
		switch (Rx_pkt[0])
		{
			case 0x01: //VPOVSP
				aTxWrite_Vpon[2]= Rx_pkt[2];
				aTxWrite_Vpon[3]= Rx_pkt[3];
				// Send states to FPGA
				HAL_UART_Transmit(&huart2, aTxWrite_Vpon, sizeof(aTxWrite_Vpon), 100);
				// Read back states
				HAL_UART_Transmit(&huart2, aTxRead_Vpon, sizeof(aTxRead_Vpon), 100);
				Flag_UART2_Signal = FALSE;
				uart2_rx_data_cnt = 0; uart2_rx_data_no_of_byte = 6;
				HAL_UART_Receive_IT(&huart2, uart2_data, 1);
				uart2_rx_tickstart = HAL_GetTick();
				while ((Flag_UART2_Signal == FALSE) && ((uint32_t)(HAL_GetTick() - uart2_rx_tickstart) < UART2_RX_TIMEOUT)){}
				if (Flag_UART2_Signal == TRUE)
				{
					if ((uart2_Rx_data[4] == aTxWrite_Vpon[2]) && (uart2_Rx_data[5] == aTxWrite_Vpon[3]))
					{
						csrData[0] = DATA_OK_CODE;		// OK, to return to user
						pbtempbuff[0x01] = aTxWrite_Vpon[2];
						pbtempbuff[0x02] = aTxWrite_Vpon[3];
					}
					else
					{
						csrData[0] = DATA_ERROR_CODE;		// ERROR
					}
				}
				else // Timeout occured
				{
					csrData[0] = 0;
				}
				data_index = 0;
				rawCsrpkt[data_index++] = Rx_pkt[0];
				rawCsrpkt[data_index++] = csrData[0];
				checksumCsr = Create_Checksum(rawCsrpkt,data_index);
				rawCsrpkt[data_index++] = checksumCsr;
				for (idx = 0; idx < data_index; idx++)
				{
					Tx_ptr[idx] = rawCsrpkt[idx];
				}
				*TxPkt_len = data_index;
				break;
			case 0x02:  //VPO=z
				aTxWrite_Vpoz[3]= Rx_pkt[3];
				// Send  command to RF ON/OFF
				HAL_UART_Transmit(&huart2, aTxWrite_Vpoz, sizeof(aTxWrite_Vpoz), 100);
				// Read back the current RF ON/OFF
				HAL_UART_Transmit(&huart2, aTxRead_Vpoz, sizeof(aTxRead_Vpoz), 100);
				Flag_UART2_Signal = FALSE;
				uart2_rx_data_cnt = 0; uart2_rx_data_no_of_byte = 6;
				HAL_UART_Receive_IT(&huart2, uart2_data, 1);
				uart2_rx_tickstart = HAL_GetTick();
				while ((Flag_UART2_Signal == FALSE) && ((uint32_t)(HAL_GetTick() - uart2_rx_tickstart) < UART2_RX_TIMEOUT)){}
				if (Flag_UART2_Signal == TRUE)
				{
					if (uart2_Rx_data[5] == aTxWrite_Vpoz[3])
					{
						csrData[0] = DATA_OK_CODE;
						pbtempbuff[0x03] = aTxWrite_Vpoz[3];
					}
					else
					{
						csrData[0] = DATA_ERROR_CODE;
					}
				}
				else // Timeout occured
				{
					csrData[0] = 0;
				}
				data_index = 0;
				rawCsrpkt[data_index++] = Rx_pkt[0];
				rawCsrpkt[data_index++] = csrData[0];
				checksumCsr = Create_Checksum(rawCsrpkt,data_index);
				rawCsrpkt[data_index++] = checksumCsr;
				for (idx = 0; idx < data_index; idx++)
				{
					Tx_ptr[idx] = rawCsrpkt[idx];
				}
				*TxPkt_len = data_index;
				break;
			case 0x04:  //VSP=z
				aTxWrite_Vspz[2] = Rx_pkt[2];
				aTxWrite_Vspz[3] = Rx_pkt[3];
				// Send command to SET POWER
				HAL_UART_Transmit(&huart2, aTxWrite_Vspz, sizeof(aTxWrite_Vspz), 100);
				// Read back "SET POWER" value
				HAL_UART_Transmit(&huart2, aTxRead_Vspz, sizeof(aTxRead_Vspz), 100);
				Flag_UART2_Signal = FALSE;
				uart2_rx_data_cnt = 0; uart2_rx_data_no_of_byte = 6;
				HAL_UART_Receive_IT(&huart2, uart2_data, 1);
				uart2_rx_tickstart = HAL_GetTick();
				while ((Flag_UART2_Signal == FALSE) && ((uint32_t)(HAL_GetTick() - uart2_rx_tickstart) < UART2_RX_TIMEOUT)){}

				if (Flag_UART2_Signal == TRUE)
				{
					if ((uart2_Rx_data[4] == aTxWrite_Vspz[2]) && (uart2_Rx_data[5] == aTxWrite_Vspz[3]))
					{
						csrData[0] = DATA_OK_CODE;
						pbtempbuff[0x04] = aTxWrite_Vspz[2];
						pbtempbuff[0x05] = aTxWrite_Vspz[3];
					}
					else
					{
						csrData[0] = DATA_ERROR_CODE;
					}
				}
				else // Timeout occured
				{
					csrData[0] = 0;
				}
				data_index = 0;
				rawCsrpkt[data_index++] = Rx_pkt[0];
				rawCsrpkt[data_index++] = csrData[0];
				checksumCsr = Create_Checksum(rawCsrpkt,data_index);
				rawCsrpkt[data_index++] = checksumCsr;
				for (idx = 0; idx < data_index; idx++)
				{
					Tx_ptr[idx] = rawCsrpkt[idx];
				}
				*TxPkt_len = data_index;
				break;
			case 0x08: //Pulse Mode
				if (Rx_pkt[1] == 0x00)
				{
					aTxWrite_Pulz[2]= Rx_pkt[2];
					aTxWrite_Pulz[3]= Rx_pkt[3];
					// Send  command to set Pulse mode ON/OFF
					HAL_UART_Transmit(&huart2, aTxWrite_Pulz, sizeof(aTxWrite_Pulz), 100);
					// Read back the Pulse mode ON/OFF
					HAL_UART_Transmit(&huart2, aTxRead_Pulz, sizeof(aTxRead_Pulz), 100);
					Flag_UART2_Signal = FALSE;
					uart2_rx_data_cnt = 0; uart2_rx_data_no_of_byte = 6;
					HAL_UART_Receive_IT(&huart2, uart2_data, 1);
					uart2_rx_tickstart = HAL_GetTick();
					while ((Flag_UART2_Signal == FALSE) && ((uint32_t)(HAL_GetTick() - uart2_rx_tickstart) < UART2_RX_TIMEOUT)){}
					if (Flag_UART2_Signal == TRUE)
					{
						if ((uart2_Rx_data[4] == aTxWrite_Pulz[2]) && uart2_Rx_data[5] == aTxWrite_Pulz[3])
						{
							csrData[0] = DATA_OK_CODE;
							pbtempbuff[0x08] = aTxWrite_Pulz[2];
							pbtempbuff[0x09] = aTxWrite_Pulz[3];
						}
						else
						{
							csrData[0] = DATA_ERROR_CODE;
						}
					}
					else // Timeout occured
					{
						csrData[0] = 0;
					}
					data_index = 0;
					rawCsrpkt[data_index++] = Rx_pkt[0];
					rawCsrpkt[data_index++] = csrData[0];
					checksumCsr = Create_Checksum(rawCsrpkt,data_index);
					rawCsrpkt[data_index++] = checksumCsr;
					for (idx = 0; idx < data_index; idx++)
					{
						Tx_ptr[idx] = rawCsrpkt[idx];
					}
					*TxPkt_len = data_index;
				}
				else if(Rx_pkt[1] == 0x02)
				{
					csrData[0] = pbtempbuff[0x08];
					csrData[1] = pbtempbuff[0x09];

					data_index = 0;
					rawCsrpkt[data_index++] = Rx_pkt[0];
					rawCsrpkt[data_index++] = Rx_pkt[1];
					rawCsrpkt[data_index++] = csrData[0];
					rawCsrpkt[data_index++] = csrData[1];
					checksumCsr = Create_Checksum(rawCsrpkt,data_index);
					rawCsrpkt[data_index++] = checksumCsr;
					for (idx = 0; idx < data_index; idx++)
					{
						Tx_ptr[idx] = rawCsrpkt[idx];
					}
					*TxPkt_len = data_index;
				}
				else
				{
					csrData[0] = DATA_ERROR_CODE;

					data_index = 0;
					rawCsrpkt[data_index++] = Rx_pkt[0];
					rawCsrpkt[data_index++] = csrData[0];
					checksumCsr = Create_Checksum(rawCsrpkt,data_index);
					rawCsrpkt[data_index++] = checksumCsr;
					for (idx = 0; idx < data_index; idx++)
					{
						Tx_ptr[idx] = rawCsrpkt[idx];
					}
					*TxPkt_len = data_index;
				}
				break;
			case 0x7f:  //Customer or Engineer mode
				if (Rx_pkt[1] == 0x00)
				{
					if (Rx_pkt[3] == 0x0f)
					{
						pbtempbuff[0x7f] = 0x0f;   //Engineer mode
					}
					else
					{
						pbtempbuff[0x7f] = 0x00;  //Customer mode
					}
					data_index = 0;
					rawCsrpkt[data_index++] = Rx_pkt[0];
					rawCsrpkt[data_index++] = DATA_OK_CODE;
					checksumCsr = Create_Checksum(rawCsrpkt,data_index);
					rawCsrpkt[data_index++] = checksumCsr;
					for (idx = 0; idx < data_index; idx++)
					{
						Tx_ptr[idx] = rawCsrpkt[idx];
					}
					*TxPkt_len = data_index;
				}
				else if (Rx_pkt[1] == 0x01)
				{
					csrData[0] = pbtempbuff[0x7f];
					data_index = 0;
					rawCsrpkt[data_index++] = Rx_pkt[0];
					rawCsrpkt[data_index++] = Rx_pkt[1];
					rawCsrpkt[data_index++] = csrData[0];
					checksumCsr = Create_Checksum(rawCsrpkt,data_index);
					rawCsrpkt[data_index++] = checksumCsr;
					for (idx = 0; idx < data_index; idx++)
					{
						Tx_ptr[idx] = rawCsrpkt[idx];
					}
					*TxPkt_len = data_index;
				}
				else
				{
					csrData[0] = DATA_ERROR_CODE;
					data_index = 0;
					rawCsrpkt[data_index++] = Rx_pkt[0];
					rawCsrpkt[data_index++] = csrData[0];
					checksumCsr = Create_Checksum(rawCsrpkt,data_index);
					rawCsrpkt[data_index++] = checksumCsr;
					for (idx = 0; idx < data_index; idx++)
					{
						Tx_ptr[idx] = rawCsrpkt[idx];
					}
					*TxPkt_len = data_index;
				}
				break;
			default:
				break;
		}
		tResult = TLR_S_OK;
	}
	else if (((Rx_pkt[0] ==0x3c) && (Rx_pkt[1] ==1)) ||
			 ((Rx_pkt[0] ==0x3c) && (Rx_pkt[1] ==2)) ||
			 ((Rx_pkt[0] ==0x3d) && (Rx_pkt[1] ==1)) ||
			 ((Rx_pkt[0] ==0x7b) && (Rx_pkt[1] ==4)) ||
			 ((Rx_pkt[0] ==0x77) && (Rx_pkt[1] ==4)) ||
			 (Rx_pkt[0] ==0x10) ||
			 (Rx_pkt[0] ==0x14) ||
			 (Rx_pkt[0] ==0x18) ||
			 (Rx_pkt[0] ==0x1c) ||
			 (Rx_pkt[0] ==0x20) ||
			 (Rx_pkt[0] ==0x24) ||
			 (Rx_pkt[0] ==0x28) ||
			 (Rx_pkt[0] ==0x2c) ||
			 (Rx_pkt[0] ==0x30) ||
			 (Rx_pkt[0] ==0x34) ||
			 (Rx_pkt[0] ==0x38) )
	{
		currCmd = Rx_pkt[0];
		currLen = Rx_pkt[1];

		if ((uint8_t)(currCmd + currLen) < 0x3f) // make sure to send all package; data can be from byte 0x10 to byte 54
		{
			for (idx = 0; idx < currLen; idx++)
			{
				csrData[idx] = pbtempbuff[currCmd + idx];
			}
			data_index = 0;
			rawCsrpkt[data_index++] = Rx_pkt[0];
			rawCsrpkt[data_index++] = Rx_pkt[1];

			for (; data_index < (uint8_t)(currLen + 2); data_index++)
			{
				rawCsrpkt[data_index] = csrData[data_index-2];
			}

			checksumCsr = Create_Checksum(rawCsrpkt,data_index);
			rawCsrpkt[data_index++] = checksumCsr;

			for (idx = 0; idx < data_index; idx++)
			{
				Tx_ptr[idx] = rawCsrpkt[idx];
			}
			*TxPkt_len = data_index;
		}
		else if (((Rx_pkt[0] == 0x7b) && (Rx_pkt[1] == 4)) ||   //MCU Firmware version
				 ((Rx_pkt[0] == 0x77) && (Rx_pkt[1] == 4)) ||   //DTH22 Temperature
				 ((Rx_pkt[0] == 0x10) && (Rx_pkt[1] == 0x32))   )
		{
			switch (Rx_pkt[0])
			{
				case 0x7b:
					csrData[0] = pbtempbuff[0x7b];
					csrData[1] = pbtempbuff[0x7c];
					csrData[2] = pbtempbuff[0x7d];
					csrData[3] = pbtempbuff[0x7e];

					data_index = 0;
					rawCsrpkt[data_index++] = Rx_pkt[0];
					rawCsrpkt[data_index++] = Rx_pkt[1];
					rawCsrpkt[data_index++] = csrData[0];
					rawCsrpkt[data_index++] = csrData[1];
					rawCsrpkt[data_index++] = csrData[2];
					rawCsrpkt[data_index++] = csrData[3];
					checksumCsr = Create_Checksum(rawCsrpkt,data_index);
					rawCsrpkt[data_index++] = checksumCsr;
					for (idx = 0; idx < data_index; idx++)
					{
						Tx_ptr[idx] = rawCsrpkt[idx];
					}
					*TxPkt_len = data_index;
					break;
				case 0x77:
					csrData[0] = pbtempbuff[0x77]; //DTH22 Temperature
					csrData[1] = pbtempbuff[0x78];
					csrData[2] = pbtempbuff[0x79]; //DTH22 Humidity
					csrData[3] = pbtempbuff[0x7a];

					data_index = 0;
					rawCsrpkt[data_index++] = Rx_pkt[0];
					rawCsrpkt[data_index++] = Rx_pkt[1];
					rawCsrpkt[data_index++] = csrData[0];
					rawCsrpkt[data_index++] = csrData[1];
					rawCsrpkt[data_index++] = csrData[2];
					rawCsrpkt[data_index++] = csrData[3];
					checksumCsr = Create_Checksum(rawCsrpkt,data_index);
					rawCsrpkt[data_index++] = checksumCsr;
					for (idx = 0; idx < data_index; idx++)
					{
						Tx_ptr[idx] = rawCsrpkt[idx];
					}
					*TxPkt_len = data_index;
					break;
				case 0x10:
					if (Rx_pkt[1] == 0x32)
					{
						for (idx = 0; idx < 0x2e; idx++)
						{
							csrData[idx] = pbtempbuff[currCmd + idx];
						}
						data_index = 0;
						rawCsrpkt[data_index++] = Rx_pkt[0];
						rawCsrpkt[data_index++] = Rx_pkt[1];

						for (; data_index < (uint8_t)(0x2e + 2); data_index++)
						{
							rawCsrpkt[data_index] = csrData[data_index-2];
						}

						rawCsrpkt[data_index++] = pbtempbuff[0x77]; //Add DTH data
						rawCsrpkt[data_index++] = pbtempbuff[0x78];
						rawCsrpkt[data_index++] = pbtempbuff[0x79];
						rawCsrpkt[data_index++] = pbtempbuff[0x7a];

						checksumCsr = Create_Checksum(rawCsrpkt,data_index);
						rawCsrpkt[data_index++] = checksumCsr;

						for (idx = 0; idx < data_index; idx++)
						{
							Tx_ptr[idx] = rawCsrpkt[idx];
						}
						*TxPkt_len = data_index;
					}
					break;
				default:
					break;
			}
		}
		else
		{
			data_index = 0;
			rawCsrpkt[data_index++] = Rx_pkt[0];
			rawCsrpkt[data_index++] = DATA_ERROR_CODE;
			checksumCsr = Create_Checksum(rawCsrpkt,data_index);
			rawCsrpkt[data_index++] = checksumCsr;

			for (idx = 0; idx < data_index; idx++)
			{
				Tx_ptr[idx] = rawCsrpkt[idx];
			}
			*TxPkt_len = data_index;
		}
		tResult = TLR_S_OK;
	}
	return tResult;
}

uint8_t Create_Checksum(uint8_t* Pkt, uint8_t PktLen)
{
	uint8_t idx;
	uint8_t res_xor = 0x00;
	for (idx = 0; idx < PktLen; idx++)
	{

		res_xor = res_xor ^ Pkt[idx];
	}
	return res_xor;
}

uint8_t Update_param(void)
{
	/* return value of function */
	TLR_RESULT tResult = TLR_S_OK;
	HAL_GPIO_WritePin(GPIOB, LD2_Pin, GPIO_PIN_SET); //LD2 on

	if (pbtempbuff[0x7f] == 0x00) // Custommer mode
	{
		//Delivery Power
		HAL_UART_Transmit(&huart2, aTxRead_DelPow, sizeof(aTxRead_DelPow), 100);
		Flag_UART2_Signal = FALSE;
		uart2_rx_data_cnt = 0; uart2_rx_data_no_of_byte = 6;
		HAL_UART_Receive_IT(&huart2, uart2_data, 1);
		uart2_rx_tickstart = HAL_GetTick();
		while ((Flag_UART2_Signal == FALSE) && ((uint32_t)(HAL_GetTick() - uart2_rx_tickstart) < UART2_RX_TIMEOUT)){} //remove time
		if (Flag_UART2_Signal == TRUE)
		{
			//Moving average filter
			char delPwrByte[10], *q;
			sprintf(delPwrByte, "0x%02X%02X%02X%02X", uart2_Rx_data[2], uart2_Rx_data[3], uart2_Rx_data[4], uart2_Rx_data[5]);
			int delPwrInt = strtol(delPwrByte, &q, 16);
			//DelPwrFiltered = Moving_Average_Compute(delPwrInt, &DelPwrFilterStruct, DelPwrFilterWindow);
			//delPwr_fo = (int) DelPwrFiltered;
			delPwr_fo = delPwrInt;
			pbtempbuff[0x10]= (delPwr_fo >> 24) & 0xFF;
			pbtempbuff[0x11]= (delPwr_fo >> 16) & 0xFF;
			pbtempbuff[0x12]= (delPwr_fo >> 8 ) & 0xFF;
			pbtempbuff[0x13]= delPwr_fo         & 0xFF;
		}
		else // Timeout occured
		{
			__HAL_UART_FLUSH_DRREGISTER(&huart2);
		}
		HAL_Delay(timer_value);

		//Set Power
		HAL_UART_Transmit(&huart2, aTxRead_SetPow, sizeof(aTxRead_SetPow), 100);
		Flag_UART2_Signal = FALSE;
		uart2_rx_data_cnt = 0; uart2_rx_data_no_of_byte = 6;
		HAL_UART_Receive_IT(&huart2, uart2_data, 1);
		uart2_rx_tickstart = HAL_GetTick();
		while ((Flag_UART2_Signal == FALSE) && ((uint32_t)(HAL_GetTick() - uart2_rx_tickstart) < UART2_RX_TIMEOUT)){}
		if (Flag_UART2_Signal == TRUE)
		{
			//Moving average filter
			char setPwrByte[10], *q;
			sprintf(setPwrByte, "0x%02X%02X%02X%02X", uart2_Rx_data[2], uart2_Rx_data[3], uart2_Rx_data[4], uart2_Rx_data[5]);
			int setPwrInt = strtol(setPwrByte, &q, 16);
			//SetPwrFiltered = Moving_Average_Compute(setPwrInt, &SetPwrFilterStruct, SetPwrFilterWindow);
			//setPwr_fo = (int) SetPwrFiltered;
			setPwr_fo = setPwrInt;
			pbtempbuff[0x14]= (setPwr_fo >> 24) & 0xFF;
			pbtempbuff[0x15]= (setPwr_fo >> 16) & 0xFF;
			pbtempbuff[0x16]= (setPwr_fo >> 8 ) & 0xFF;
			pbtempbuff[0x17]= setPwr_fo         & 0xFF;
		}
		else // Timeout occured
		{
			__HAL_UART_FLUSH_DRREGISTER(&huart2);
		}
		HAL_Delay(timer_value);

		//DC Voltage
		HAL_UART_Transmit(&huart2, aTxRead_DcVol, sizeof(aTxRead_DcVol), 100);
		Flag_UART2_Signal = FALSE;
		uart2_rx_data_cnt = 0; uart2_rx_data_no_of_byte = 6;
		HAL_UART_Receive_IT(&huart2, uart2_data, 1);
		uart2_rx_tickstart = HAL_GetTick();
		while ((Flag_UART2_Signal == FALSE) && ((uint32_t)(HAL_GetTick() - uart2_rx_tickstart) < UART2_RX_TIMEOUT)){}
		if (Flag_UART2_Signal == TRUE)
		{
			//Moving average filter
			char dcVolByte[10], *q;
			sprintf(dcVolByte, "0x%02X%02X%02X%02X", uart2_Rx_data[2], uart2_Rx_data[3], uart2_Rx_data[4], uart2_Rx_data[5]);
			int dcVolInt = strtol(dcVolByte, &q, 16);
			double dcVolf = dcVolInt/1000.0f;
			//DcVoltFiltered = Moving_Average_Compute(dcVolf, &DcVoltFilterStruct, DcVoltFilterWindow);
			//dcVol_fo = (float) DcVoltFiltered;
			//dcVolInt = (int) DcVoltFiltered * 10; // Send 1 digit to user
			dcVol_fo = (float) dcVolf;
			dcVolInt = (int) (dcVolf * 10.0f); // Send 1 digit to user
			pbtempbuff[0x18]= (dcVolInt >> 24) & 0xFF;
			pbtempbuff[0x19]= (dcVolInt >> 16) & 0xFF;
			pbtempbuff[0x1a]= (dcVolInt >> 8 ) & 0xFF;
			pbtempbuff[0x1b]= dcVolInt         & 0xFF;
		}
		else // Timeout occured
		{
			__HAL_UART_FLUSH_DRREGISTER(&huart2);
		}
		HAL_Delay(timer_value);

		//DC Current
		HAL_UART_Transmit(&huart2, aTxRead_DcCur, sizeof(aTxRead_DcCur), 100);
		Flag_UART2_Signal = FALSE;
		uart2_rx_data_cnt = 0; uart2_rx_data_no_of_byte = 6;
		HAL_UART_Receive_IT(&huart2, uart2_data, 1);
		uart2_rx_tickstart = HAL_GetTick();
		while ((Flag_UART2_Signal == FALSE) && ((uint32_t)(HAL_GetTick() - uart2_rx_tickstart) < UART2_RX_TIMEOUT)){}
		if (Flag_UART2_Signal == TRUE)
		{
			//Moving average filter
			char dcCurByte[10], *q;
			sprintf(dcCurByte, "0x%02X%02X%02X%02X", uart2_Rx_data[2], uart2_Rx_data[3], uart2_Rx_data[4], uart2_Rx_data[5]);
			int dcCurInt = strtol(dcCurByte, &q, 16);
			double dcCurf = dcCurInt/1000.0f;
			//DcCurrFiltered = Moving_Average_Compute(dcCurf, &DcCurrFilterStruct, DcCurrFilterWindow);
			//dcCur_fo = (float) DcCurrFiltered;
			//dcCurInt = (int) DcCurrFiltered * 10;  // Send 1 digit to user
			dcCur_fo = (float) dcCurf;
			dcCurInt = (int) (dcCurf * 10.0f);  // Send 1 digit to user
			pbtempbuff[0x1c]= (dcCurInt >> 24) & 0xFF;
			pbtempbuff[0x1d]= (dcCurInt >> 16) & 0xFF;
			pbtempbuff[0x1e]= (dcCurInt >> 8 ) & 0xFF;
			pbtempbuff[0x1f]= dcCurInt         & 0xFF;
		}
		else // Timeout occured
		{
			__HAL_UART_FLUSH_DRREGISTER(&huart2);
		}
		HAL_Delay(timer_value);

		//Frequency
		HAL_UART_Transmit(&huart2, aTxRead_Freq, sizeof(aTxRead_Freq), 100);
		Flag_UART2_Signal = FALSE;
		uart2_rx_data_cnt = 0; uart2_rx_data_no_of_byte = 6;
		HAL_UART_Receive_IT(&huart2, uart2_data, 1);
		uart2_rx_tickstart = HAL_GetTick();
		while ((Flag_UART2_Signal == FALSE) && ((uint32_t)(HAL_GetTick() - uart2_rx_tickstart) < UART2_RX_TIMEOUT)){}
		if (Flag_UART2_Signal == TRUE)
		{
			//Moving average filter
			char freqByte[10], *q;
			sprintf(freqByte, "0x%02X%02X%02X%02X", uart2_Rx_data[2], uart2_Rx_data[3], uart2_Rx_data[4], uart2_Rx_data[5]);
			int freqInt = strtol(freqByte, &q, 16);
			//FreqFiltered = Moving_Average_Compute(freqInt, &FreqFilterStruct, FreqFilterWindow);
			//freq_fo = (int) FreqFiltered;
			freq_fo = freqInt;
			pbtempbuff[0x20] = (freq_fo >> 24) & 0xFF;
			pbtempbuff[0x21] = (freq_fo >> 16) & 0xFF;
			pbtempbuff[0x22] = (freq_fo >> 8 ) & 0xFF;
			pbtempbuff[0x23] = freq_fo         & 0xFF;
		}
		else // Timeout occured
		{
			__HAL_UART_FLUSH_DRREGISTER(&huart2);
		}
		HAL_Delay(timer_value);

		//ICM level
		HAL_UART_Transmit(&huart2, aTxRead_IcmLevel, sizeof(aTxRead_IcmLevel), 100);
		Flag_UART2_Signal = FALSE;
		uart2_rx_data_cnt = 0; uart2_rx_data_no_of_byte = 6;
		HAL_UART_Receive_IT(&huart2, uart2_data, 1);
		uart2_rx_tickstart = HAL_GetTick();
		while ((Flag_UART2_Signal == FALSE) && ((uint32_t)(HAL_GetTick() - uart2_rx_tickstart) < UART2_RX_TIMEOUT)){}
		if (Flag_UART2_Signal == TRUE)
		{
			char icmLevelByte[6], *q;
			sprintf(icmLevelByte, "0x%02X%02X", uart2_Rx_data[4], uart2_Rx_data[5]);
			int icmLevelInt = strtol(icmLevelByte, &q, 16);
			icmLevel_fo = icmLevelInt;
		}
		else // Timeout occured
		{
			__HAL_UART_FLUSH_DRREGISTER(&huart2);
		}
		HAL_Delay(timer_value);

		//ICM full level
		HAL_UART_Transmit(&huart2, aTxRead_IcmFull, sizeof(aTxRead_IcmFull), 100);
		Flag_UART2_Signal = FALSE;
		uart2_rx_data_cnt = 0; uart2_rx_data_no_of_byte = 6;
		HAL_UART_Receive_IT(&huart2, uart2_data, 1);
		uart2_rx_tickstart = HAL_GetTick();
		while ((Flag_UART2_Signal == FALSE) && ((uint32_t)(HAL_GetTick() - uart2_rx_tickstart) < UART2_RX_TIMEOUT)){}
		if (Flag_UART2_Signal == TRUE)
		{
			char icmFullByte[6], *q;
			sprintf(icmFullByte, "0x%02X%02X", uart2_Rx_data[4], uart2_Rx_data[5]);
			int icmFullInt = strtol(icmFullByte, &q, 16);
			icmFull_fo = icmFullInt;
		}
		else // Timeout occured
		{
			__HAL_UART_FLUSH_DRREGISTER(&huart2);
		}
		HAL_Delay(timer_value);

		//Phase
		HAL_UART_Transmit(&huart2, aTxRead_Phase, sizeof(aTxRead_Phase), 100);
		Flag_UART2_Signal = FALSE;
		uart2_rx_data_cnt = 0; uart2_rx_data_no_of_byte = 6;
		HAL_UART_Receive_IT(&huart2, uart2_data, 1);
		uart2_rx_tickstart = HAL_GetTick();
		while ((Flag_UART2_Signal == FALSE) && ((uint32_t)(HAL_GetTick() - uart2_rx_tickstart) < UART2_RX_TIMEOUT)){}
		if (Flag_UART2_Signal == TRUE)
		{
			//abs(RF phase) > 1.0 -> RF phase = 0.0
			uint8_t phaseArray[4] = {uart2_Rx_data[2], uart2_Rx_data[3],uart2_Rx_data[4], uart2_Rx_data[5]};
			uint8_t phaseSignedValue = (uart2_Rx_data[2] >> 7) & 0xFF;
			int phaseSigned;
			if (phaseSignedValue == 0x01)
			{
				phaseSigned = -1;
			}
			else
			{
				phaseSigned = 1;
			}
			char phaseByte[10], *q;
			sprintf(phaseByte, "0x%02X%02X%02X%02X", (uart2_Rx_data[2] & 0b01111111), uart2_Rx_data[3], uart2_Rx_data[4], uart2_Rx_data[5]);
			int phaseInt = strtol(phaseByte, &q, 16);
			float RFtheta = (float) ((phaseInt/1000.0f) * phaseSigned);
			if(fabs(RFtheta) < 1.0f )
			{
				rfPhase_fo = RFtheta;
			}
			else
			{
				rfPhase_fo = 0.0f;
			}
			int rfPhaInt = (int) (fabs(rfPhase_fo) * 10.0f);  //send to user 1 digit absolute value
			pbtempbuff[0x24]= (rfPhaInt >> 24) & 0xFF;
			pbtempbuff[0x25]= (rfPhaInt >> 16) & 0xFF;
			pbtempbuff[0x26]= (rfPhaInt >> 8 ) & 0xFF;
			pbtempbuff[0x27]= rfPhaInt         & 0xFF;
		}
		else // Timeout occured
		{
			__HAL_UART_FLUSH_DRREGISTER(&huart2);
		}
		HAL_Delay(timer_value);

		//Run Mode
		HAL_UART_Transmit(&huart2, aTxRead_RunMod, sizeof(aTxRead_RunMod), 100);
		Flag_UART2_Signal = FALSE;
		uart2_rx_data_cnt = 0; uart2_rx_data_no_of_byte = 6;
		HAL_UART_Receive_IT(&huart2, uart2_data, 1);
		uart2_rx_tickstart = HAL_GetTick();
		while ((Flag_UART2_Signal == FALSE) && ((uint32_t)(HAL_GetTick() - uart2_rx_tickstart) < UART2_RX_TIMEOUT)){}
		if (Flag_UART2_Signal == TRUE)
		{
			pbtempbuff[0x3c]= uart2_Rx_data[5];
		}
		else // Timeout occured
		{
			__HAL_UART_FLUSH_DRREGISTER(&huart2);
		}
		HAL_Delay(timer_value);

		//Interlock
		HAL_UART_Transmit(&huart2, aTxRead_Interlock, sizeof(aTxRead_Interlock), 100);
		Flag_UART2_Signal = FALSE;
		uart2_rx_data_cnt = 0; uart2_rx_data_no_of_byte = 6;
		HAL_UART_Receive_IT(&huart2, uart2_data, 1);
		uart2_rx_tickstart = HAL_GetTick();
		while ((Flag_UART2_Signal == FALSE) && ((uint32_t)(HAL_GetTick() - uart2_rx_tickstart) < UART2_RX_TIMEOUT)){}
		if (Flag_UART2_Signal == TRUE)
		{
			pbtempbuff[0x3d]= uart2_Rx_data[5];
		}
		else // Timeout occured
		{
			__HAL_UART_FLUSH_DRREGISTER(&huart2);
		}
		HAL_Delay(timer_value);

		//Calculate RF Voltage, RF current, Imp R, Imp X, QFR
		if ((pbtempbuff[0x3c] == 0x04) && (icmLevel_fo != 0) && (icmLevel_fo != 65535) && (icmFull_fo != 0) && (icmFull_fo != 65535)
				                       && (dcVol_fo != 0))
		{
			//RF Voltage
			rfVolt_fo = 1.2732f * dcVol_fo * (0.2f + (0.8f * (((float)icmLevel_fo) / ((float)icmFull_fo)))) * 0.7071f;
			int rfVolInt = (int) (rfVolt_fo * 1000.0f);
			pbtempbuff[0x28]= (rfVolInt >> 24) & 0xFF;
			pbtempbuff[0x29]= (rfVolInt >> 16) & 0xFF;
			pbtempbuff[0x2a]= (rfVolInt >> 8 ) & 0xFF;
			pbtempbuff[0x2b]= rfVolInt         & 0xFF;
			//RF Current
			if (rfVolt_fo != 0)
			{
				rfCurr_fo = ((float)delPwr_fo) / (rfVolt_fo * cosf(rfPhase_fo * PI / 180.0f));
			}
			else
			{
				rfCurr_fo = 0.0f;
			}
			int rfCurInt = (int) (rfCurr_fo * 1000.0f);
			pbtempbuff[0x2c]= (rfCurInt >> 24) & 0xFF;
			pbtempbuff[0x2d]= (rfCurInt >> 16) & 0xFF;
			pbtempbuff[0x2e]= (rfCurInt >> 8 ) & 0xFF;
			pbtempbuff[0x2f]= rfCurInt         & 0xFF;
			//Real Plasma Impedence
			if (rfCurr_fo != 0)
			{
				impR_fo = ((float)delPwr_fo) / (rfCurr_fo * rfCurr_fo);
			}
			else
			{
				impR_fo = 0.0f;
			}
			int impRInt = (int) (impR_fo * 1000.0f);
			pbtempbuff[0x30]= (impRInt >> 24) & 0xFF;
			pbtempbuff[0x31]= (impRInt >> 16) & 0xFF;
			pbtempbuff[0x32]= (impRInt >> 8 ) & 0xFF;
			pbtempbuff[0x33]= impRInt         & 0xFF;
			//Imaginary Plasma Impedence
			impX_fo = impR_fo * tanf(rfPhase_fo * PI / 180.0f);
			int impXInt = (int) (impX_fo * 1000.0f);
			impXInt = fabs(impXInt);                //Send the absolute value to user
			pbtempbuff[0x34]= (impXInt >> 24) & 0xFF;
			pbtempbuff[0x35]= (impXInt >> 16) & 0xFF;
			pbtempbuff[0x36]= (impXInt >> 8 ) & 0xFF;
			pbtempbuff[0x37]= impXInt         & 0xFF;
			//QFR
			float absTheta = fabs(rfPhase_fo);
			qfr_fo = (1.0f + (absTheta/360.0f)) / (1.0f - (absTheta/360.0f));
			int qfrInt = (int) (qfr_fo * 10.0f);
			pbtempbuff[0x38]= (qfrInt >> 24) & 0xFF;
			pbtempbuff[0x39]= (qfrInt >> 16) & 0xFF;
			pbtempbuff[0x3a]= (qfrInt >> 8 ) & 0xFF;
			pbtempbuff[0x3b]=  qfrInt        & 0xFF;
		}
		else
		{
			//Assign all parameters to be zero
			for (uint8_t i = 0x18; i < 0x3c; i++)
			{
				pbtempbuff[i] = 0x00;
			}
		}

		//Pulse Mode
		HAL_UART_Transmit(&huart2, aTxRead_Pulz, sizeof(aTxRead_Pulz), 100);
		Flag_UART2_Signal = FALSE;
		uart2_rx_data_cnt = 0; uart2_rx_data_no_of_byte = 6;
		HAL_UART_Receive_IT(&huart2, uart2_data, 1);
		uart2_rx_tickstart = HAL_GetTick();
		while ((Flag_UART2_Signal == FALSE) && ((uint32_t)(HAL_GetTick() - uart2_rx_tickstart) < UART2_RX_TIMEOUT)){}
		if (Flag_UART2_Signal == TRUE)
		{
			pbtempbuff[0x08]= uart2_Rx_data[4];
			pbtempbuff[0x09]= uart2_Rx_data[5];
		}
		else // Timeout occured
		{
			__HAL_UART_FLUSH_DRREGISTER(&huart2);
		}
	}
	else  // Engineer mode =============================================================
	{
		//Delivery Power
		HAL_UART_Transmit(&huart2, aTxRead_DelPow, sizeof(aTxRead_DelPow), 100);
		Flag_UART2_Signal = FALSE;
		uart2_rx_data_cnt = 0; uart2_rx_data_no_of_byte = 6;
		HAL_UART_Receive_IT(&huart2, uart2_data, 1);
		uart2_rx_tickstart = HAL_GetTick();
		while ((Flag_UART2_Signal == FALSE) && ((uint32_t)(HAL_GetTick() - uart2_rx_tickstart) < UART2_RX_TIMEOUT)){} //remove time
		if (Flag_UART2_Signal == TRUE)
		{
			pbtempbuff[0x10]= uart2_Rx_data[2];
			pbtempbuff[0x11]= uart2_Rx_data[3];
			pbtempbuff[0x12]= uart2_Rx_data[4];
			pbtempbuff[0x13]= uart2_Rx_data[5];
		}
		else // Timeout occured
		{
			__HAL_UART_FLUSH_DRREGISTER(&huart2);
		}
		HAL_Delay(timer_value);

		//Set Power
		HAL_UART_Transmit(&huart2, aTxRead_SetPow, sizeof(aTxRead_SetPow), 100);
		Flag_UART2_Signal = FALSE;
		uart2_rx_data_cnt = 0; uart2_rx_data_no_of_byte = 6;
		HAL_UART_Receive_IT(&huart2, uart2_data, 1);
		uart2_rx_tickstart = HAL_GetTick();
		while ((Flag_UART2_Signal == FALSE) && ((uint32_t)(HAL_GetTick() - uart2_rx_tickstart) < UART2_RX_TIMEOUT)){}
		if (Flag_UART2_Signal == TRUE)
		{
			pbtempbuff[0x14]= uart2_Rx_data[2];
			pbtempbuff[0x15]= uart2_Rx_data[3];
			pbtempbuff[0x16]= uart2_Rx_data[4];
			pbtempbuff[0x17]= uart2_Rx_data[5];
		}
		else // Timeout occured
		{
			__HAL_UART_FLUSH_DRREGISTER(&huart2);
		}
		HAL_Delay(timer_value);

		//DC Voltage
		HAL_UART_Transmit(&huart2, aTxRead_DcVol, sizeof(aTxRead_DcVol), 100);
		Flag_UART2_Signal = FALSE;
		uart2_rx_data_cnt = 0; uart2_rx_data_no_of_byte = 6;
		HAL_UART_Receive_IT(&huart2, uart2_data, 1);
		uart2_rx_tickstart = HAL_GetTick();
		while ((Flag_UART2_Signal == FALSE) && ((uint32_t)(HAL_GetTick() - uart2_rx_tickstart) < UART2_RX_TIMEOUT)){}
		if (Flag_UART2_Signal == TRUE)
		{
			pbtempbuff[0x18]= uart2_Rx_data[2];
			pbtempbuff[0x19]= uart2_Rx_data[3];
			pbtempbuff[0x1a]= uart2_Rx_data[4];
			pbtempbuff[0x1b]= uart2_Rx_data[5];
		}
		else // Timeout occured
		{
			__HAL_UART_FLUSH_DRREGISTER(&huart2);
		}
		HAL_Delay(timer_value);

		//DC Current
		HAL_UART_Transmit(&huart2, aTxRead_DcCur, sizeof(aTxRead_DcCur), 100);
		Flag_UART2_Signal = FALSE;
		uart2_rx_data_cnt = 0; uart2_rx_data_no_of_byte = 6;
		HAL_UART_Receive_IT(&huart2, uart2_data, 1);
		uart2_rx_tickstart = HAL_GetTick();
		while ((Flag_UART2_Signal == FALSE) && ((uint32_t)(HAL_GetTick() - uart2_rx_tickstart) < UART2_RX_TIMEOUT)){}
		if (Flag_UART2_Signal == TRUE)
		{
			pbtempbuff[0x1c]= uart2_Rx_data[2];
			pbtempbuff[0x1d]= uart2_Rx_data[3];
			pbtempbuff[0x1e]= uart2_Rx_data[4];
			pbtempbuff[0x1f]= uart2_Rx_data[5];
		}
		else // Timeout occured
		{
			__HAL_UART_FLUSH_DRREGISTER(&huart2);
		}
		HAL_Delay(timer_value);

		//Frequency
		HAL_UART_Transmit(&huart2, aTxRead_Freq, sizeof(aTxRead_Freq), 100);
		Flag_UART2_Signal = FALSE;
		uart2_rx_data_cnt = 0; uart2_rx_data_no_of_byte = 6;
		HAL_UART_Receive_IT(&huart2, uart2_data, 1);
		uart2_rx_tickstart = HAL_GetTick();
		while ((Flag_UART2_Signal == FALSE) && ((uint32_t)(HAL_GetTick() - uart2_rx_tickstart) < UART2_RX_TIMEOUT)){}
		if (Flag_UART2_Signal == TRUE)
		{
			pbtempbuff[0x20]= uart2_Rx_data[2];
			pbtempbuff[0x21]= uart2_Rx_data[3];
			pbtempbuff[0x22]= uart2_Rx_data[4];
			pbtempbuff[0x23]= uart2_Rx_data[5];
		}
		else // Timeout occured
		{
			__HAL_UART_FLUSH_DRREGISTER(&huart2);
		}
		HAL_Delay(timer_value);

		//Phase
		HAL_UART_Transmit(&huart2, aTxRead_Phase, sizeof(aTxRead_Phase), 100);
		Flag_UART2_Signal = FALSE;
		uart2_rx_data_cnt = 0; uart2_rx_data_no_of_byte = 6;
		HAL_UART_Receive_IT(&huart2, uart2_data, 1);
		uart2_rx_tickstart = HAL_GetTick();
		while ((Flag_UART2_Signal == FALSE) && ((uint32_t)(HAL_GetTick() - uart2_rx_tickstart) < UART2_RX_TIMEOUT)){}
		if (Flag_UART2_Signal == TRUE)
		{
			//pbtempbuff[0x24]= uart2_Rx_data[2];
			//pbtempbuff[0x25]= uart2_Rx_data[3];
			//pbtempbuff[0x26]= uart2_Rx_data[4];
			//pbtempbuff[0x27]= uart2_Rx_data[5];

			//Engineer mode : send absolute value with 3 digit
			char phaseByte[10], *q;
			sprintf(phaseByte, "0x%02X%02X%02X%02X", (uart2_Rx_data[2] & 0b01111111), uart2_Rx_data[3], uart2_Rx_data[4], uart2_Rx_data[5]);
			int phaseInt = strtol(phaseByte, &q, 16);
			pbtempbuff[0x24]= (phaseInt >> 24) & 0xFF;
			pbtempbuff[0x25]= (phaseInt >> 16) & 0xFF;
			pbtempbuff[0x26]= (phaseInt >> 8 ) & 0xFF;
			pbtempbuff[0x27]= phaseInt         & 0xFF;
		}
		else // Timeout occured
		{
			__HAL_UART_FLUSH_DRREGISTER(&huart2);
		}
		HAL_Delay(timer_value);

		//RF Voltage
		HAL_UART_Transmit(&huart2, aTxRead_RfVol, sizeof(aTxRead_RfVol), 100);
		Flag_UART2_Signal = FALSE;
		uart2_rx_data_cnt = 0; uart2_rx_data_no_of_byte = 6;
		HAL_UART_Receive_IT(&huart2, uart2_data, 1);
		uart2_rx_tickstart = HAL_GetTick();
		while ((Flag_UART2_Signal == FALSE) && ((uint32_t)(HAL_GetTick() - uart2_rx_tickstart) < UART2_RX_TIMEOUT)){}
		if (Flag_UART2_Signal == TRUE)
		{
			pbtempbuff[0x28]= uart2_Rx_data[2];
			pbtempbuff[0x29]= uart2_Rx_data[3];
			pbtempbuff[0x2a]= uart2_Rx_data[4];
			pbtempbuff[0x2b]= uart2_Rx_data[5];
		}
		else // Timeout occured
		{
			__HAL_UART_FLUSH_DRREGISTER(&huart2);
		}
		HAL_Delay(timer_value);

		//RF Current
		HAL_UART_Transmit(&huart2, aTxRead_RfCur, sizeof(aTxRead_RfCur), 100);
		Flag_UART2_Signal = FALSE;
		uart2_rx_data_cnt = 0; uart2_rx_data_no_of_byte = 6;
		HAL_UART_Receive_IT(&huart2, uart2_data, 1);
		uart2_rx_tickstart = HAL_GetTick();
		while ((Flag_UART2_Signal == FALSE) && ((uint32_t)(HAL_GetTick() - uart2_rx_tickstart) < UART2_RX_TIMEOUT)){}
		if (Flag_UART2_Signal == TRUE)
		{
			pbtempbuff[0x2c]= uart2_Rx_data[2];
			pbtempbuff[0x2d]= uart2_Rx_data[3];
			pbtempbuff[0x2e]= uart2_Rx_data[4];
			pbtempbuff[0x2f]= uart2_Rx_data[5];
		}
		else // Timeout occured
		{
			__HAL_UART_FLUSH_DRREGISTER(&huart2);
		}
		HAL_Delay(timer_value);

		//Real Plasma Impedence
		HAL_UART_Transmit(&huart2, aTxRead_RpIpm, sizeof(aTxRead_RpIpm), 100);
		Flag_UART2_Signal = FALSE;
		uart2_rx_data_cnt = 0; uart2_rx_data_no_of_byte = 6;
		HAL_UART_Receive_IT(&huart2, uart2_data, 1);
		uart2_rx_tickstart = HAL_GetTick();
		while ((Flag_UART2_Signal == FALSE) && ((uint32_t)(HAL_GetTick() - uart2_rx_tickstart) < UART2_RX_TIMEOUT)){}
		if (Flag_UART2_Signal == TRUE)
		{
			pbtempbuff[0x30]= uart2_Rx_data[2];
			pbtempbuff[0x31]= uart2_Rx_data[3];
			pbtempbuff[0x32]= uart2_Rx_data[4];
			pbtempbuff[0x33]= uart2_Rx_data[5];
		}
		else // Timeout occured
		{
			__HAL_UART_FLUSH_DRREGISTER(&huart2);
		}
		HAL_Delay(timer_value);

		//Imaginary Plasma Impedence
		HAL_UART_Transmit(&huart2, aTxRead_IpIpm, sizeof(aTxRead_IpIpm), 100);
		Flag_UART2_Signal = FALSE;
		uart2_rx_data_cnt = 0; uart2_rx_data_no_of_byte = 6;
		HAL_UART_Receive_IT(&huart2, uart2_data, 1);
		uart2_rx_tickstart = HAL_GetTick();
		while ((Flag_UART2_Signal == FALSE) && ((uint32_t)(HAL_GetTick() - uart2_rx_tickstart) < UART2_RX_TIMEOUT)){}
		if (Flag_UART2_Signal == TRUE)
		{
			//pbtempbuff[0x34]= uart2_Rx_data[2];
			//pbtempbuff[0x35]= uart2_Rx_data[3];
			//pbtempbuff[0x36]= uart2_Rx_data[4];
			//pbtempbuff[0x37]= uart2_Rx_data[5];

			//Engineer mode : send absolute value with 3 digit
			char impXByte[10], *q;
			sprintf(impXByte, "0x%02X%02X%02X%02X", (uart2_Rx_data[2] & 0b01111111), uart2_Rx_data[3], uart2_Rx_data[4], uart2_Rx_data[5]);
			int impXInt = strtol(impXByte, &q, 16);
			pbtempbuff[0x34]= (impXInt >> 24) & 0xFF;
			pbtempbuff[0x35]= (impXInt >> 16) & 0xFF;
			pbtempbuff[0x36]= (impXInt >> 8 ) & 0xFF;
			pbtempbuff[0x37]= impXInt         & 0xFF;
		}
		else // Timeout occured
		{
			__HAL_UART_FLUSH_DRREGISTER(&huart2);
		}
		HAL_Delay(timer_value);

		//QFR
		HAL_UART_Transmit(&huart2, aTxRead_Qfr, sizeof(aTxRead_Qfr), 100);
		Flag_UART2_Signal = FALSE;
		uart2_rx_data_cnt = 0; uart2_rx_data_no_of_byte = 6;
		HAL_UART_Receive_IT(&huart2, uart2_data, 1);
		uart2_rx_tickstart = HAL_GetTick();
		while ((Flag_UART2_Signal == FALSE) && ((uint32_t)(HAL_GetTick() - uart2_rx_tickstart) < UART2_RX_TIMEOUT)){}
		if (Flag_UART2_Signal == TRUE)
		{
			pbtempbuff[0x38]= uart2_Rx_data[2];
			pbtempbuff[0x39]= uart2_Rx_data[3];
			pbtempbuff[0x3a]= uart2_Rx_data[4];
			pbtempbuff[0x3b]= uart2_Rx_data[5];
		}
		else // Timeout occured
		{
			__HAL_UART_FLUSH_DRREGISTER(&huart2);
		}
		HAL_Delay(timer_value);

		//Run Mode
		HAL_UART_Transmit(&huart2, aTxRead_RunMod, sizeof(aTxRead_RunMod), 100);
		Flag_UART2_Signal = FALSE;
		uart2_rx_data_cnt = 0; uart2_rx_data_no_of_byte = 6;
		HAL_UART_Receive_IT(&huart2, uart2_data, 1);
		uart2_rx_tickstart = HAL_GetTick();
		while ((Flag_UART2_Signal == FALSE) && ((uint32_t)(HAL_GetTick() - uart2_rx_tickstart) < UART2_RX_TIMEOUT)){}
		if (Flag_UART2_Signal == TRUE)
		{
			pbtempbuff[0x3c]= uart2_Rx_data[5];
		}
		else // Timeout occured
		{
			__HAL_UART_FLUSH_DRREGISTER(&huart2);
		}
		HAL_Delay(timer_value);

		//Interlock
		HAL_UART_Transmit(&huart2, aTxRead_Interlock, sizeof(aTxRead_Interlock), 100);
		Flag_UART2_Signal = FALSE;
		uart2_rx_data_cnt = 0; uart2_rx_data_no_of_byte = 6;
		HAL_UART_Receive_IT(&huart2, uart2_data, 1);
		uart2_rx_tickstart = HAL_GetTick();
		while ((Flag_UART2_Signal == FALSE) && ((uint32_t)(HAL_GetTick() - uart2_rx_tickstart) < UART2_RX_TIMEOUT)){}
		if (Flag_UART2_Signal == TRUE)
		{
			pbtempbuff[0x3d]= uart2_Rx_data[5];
		}
		else // Timeout occured
		{
			__HAL_UART_FLUSH_DRREGISTER(&huart2);
		}
		HAL_Delay(timer_value);

		//Pulse Mode
		HAL_UART_Transmit(&huart2, aTxRead_Pulz, sizeof(aTxRead_Pulz), 100);
		Flag_UART2_Signal = FALSE;
		uart2_rx_data_cnt = 0; uart2_rx_data_no_of_byte = 6;
		HAL_UART_Receive_IT(&huart2, uart2_data, 1);
		uart2_rx_tickstart = HAL_GetTick();
		while ((Flag_UART2_Signal == FALSE) && ((uint32_t)(HAL_GetTick() - uart2_rx_tickstart) < UART2_RX_TIMEOUT)){}
		if (Flag_UART2_Signal == TRUE)
		{
			pbtempbuff[0x08]= uart2_Rx_data[4];
			pbtempbuff[0x09]= uart2_Rx_data[5];
		}
		else // Timeout occured
		{
			__HAL_UART_FLUSH_DRREGISTER(&huart2);
		}
	}

	return tResult;
}

uint8_t CheckAndProcessCmd(void)
{
	if (Flag_UART3_Signal == TRUE)
	{
		if (uart3_Rx_data[0] != 0x00) {
			App_processCMD(uart3_Rx_data, uart3_rx_data_no_of_byte,
					uart2_Tx_data, &Tx_len);
			HAL_UART_Transmit(&huart3, uart2_Tx_data, (uint16_t) Tx_len, 500);
			uart3_Rx_data[0] = 0x00;
		}
		Flag_UART3_Signal = FALSE;
		__HAL_UART_FLUSH_DRREGISTER(&huart3);
	} else
	{
		//Timeout occured
		if ((uart3_rx_start_receive_flag == 1)
				&& ((uint32_t) (HAL_GetTick() - uart3_rx_tickstart)
						>= UART3_RX_TIMEOUT ))
		{
			__HAL_UART_FLUSH_DRREGISTER(&huart3);
			uart3_rx_data_cnt = 0;
			uart3_rx_start_receive_flag = 0;
			HAL_UART_Receive_IT(&huart3, uart3_data, 1);
			Flag_UART3_Signal = FALSE;
		}
	}
	return 0;
}

/**
  * @brief  This function initializes filter's data structure.
	* @param  filter_struct : Data structure
  * @retval None.
  */
void Moving_Average_Init(FilterTypeDef* filter_struct, int windowLength)
{
	filter_struct->Sum = 0.0;
	filter_struct->WindowPointer = 0;
	for(uint32_t i=0; i<windowLength; i++)
	{
		filter_struct->History[i] = 0.0;
	}
}

/**
  * @brief  This function filters data with moving average filter.
	* @param  raw_data : input raw sensor data.
	* @param  filter_struct : Data structure
  * @retval Filtered value.
  */
double Moving_Average_Compute(double raw_data, FilterTypeDef* filter_struct, int windowLength)
{
	filter_struct->Sum += raw_data;
	filter_struct->Sum -= filter_struct->History[filter_struct->WindowPointer];
	filter_struct->History[filter_struct->WindowPointer] = raw_data;
	if(filter_struct->WindowPointer < windowLength - 1)
	{
		filter_struct->WindowPointer += 1;
	}
	else
	{
		filter_struct->WindowPointer = 0;
	}
	return (filter_struct->Sum/windowLength);
}
