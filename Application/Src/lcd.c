/*
 * lcd.c
 *
 *  Created on: Nov 10, 2021
 *      Author: BACHPHI
 */

#include "lcd.h"
#include "rs232_application.h"
#include <stdio.h>
#include <stdlib.h>

extern uint8_t pbtempbuff[MAIN_BUF_SIZE];
extern UART_HandleTypeDef huart6;

uint8_t delayLine = 1;

void InitializeLCD(void)
{
	HAL_UART_Transmit(&huart6,(uint8_t*) "$I\r"  , 3, 10);
	HAL_Delay(10);
	HAL_UART_Transmit(&huart6,(uint8_t*) "$L,1\r", 5, 10);
	HAL_Delay(10);
	HAL_UART_Transmit(&huart6,(uint8_t*) "$D,1\r", 5, 10);
	HAL_Delay(10);
	HAL_UART_Transmit(&huart6,(uint8_t*) "$B,0\r", 5, 10);
	HAL_Delay(10);
	HAL_UART_Transmit(&huart6,(uint8_t*) "$C\r"  , 3, 10);
	HAL_Delay(10);
}


void PrintStartMessage(void)
{
	HAL_UART_Transmit(&huart6,(uint8_t*) "$G,1,1\r"       , 7, 10);
	HAL_UART_Transmit(&huart6,(uint8_t*) "$T,EN2CORE\r"   , 11, 10);
	HAL_UART_Transmit(&huart6,(uint8_t*) "$G,2,1\r"       , 7, 10);
	HAL_UART_Transmit(&huart6,(uint8_t*) "$T,TECHNOLOGY\r", 14, 10);
	HAL_Delay(1000);
}

void UpdateLCD(void)
{
	//Line 1
	HAL_UART_Transmit(&huart6,(uint8_t*) "$G,1,1\r", 7, 10);
	switch (pbtempbuff[0x3c])
	{
	case 0x01:
		HAL_UART_Transmit(&huart6,(uint8_t*) "$T,IGNITION READY      \r", 24, 10);
		break;
	case 0x02:
		HAL_UART_Transmit(&huart6,(uint8_t*) "$T,IGNITION START      \r", 24, 10);
		break;
	case 0x03:
		HAL_UART_Transmit(&huart6,(uint8_t*) "$T,IGNITION FAILED     \r", 24, 10);
		break;
	case 0x04:
		HAL_UART_Transmit(&huart6,(uint8_t*) "$T,NORMAL OPERATION    \r", 24, 10);
		break;
	case 0x05:
		HAL_UART_Transmit(&huart6,(uint8_t*) "$T,USER OFF            \r", 24, 10);
		break;
	case 0x06:
		HAL_UART_Transmit(&huart6,(uint8_t*) "$T,INTERLOCK           \r", 24, 10);
		break;
	case 0x07:
		HAL_UART_Transmit(&huart6,(uint8_t*) "$T,DC DISCHARGING      \r", 24, 10);
		break;
	case 0x08:
		HAL_UART_Transmit(&huart6,(uint8_t*) "$T,INITIALIZE          \r", 24, 10);
		break;
	case 0x09:
		HAL_UART_Transmit(&huart6,(uint8_t*) "$T,RFG INITIALIZE      \r", 24, 10);
		break;
	case 0x0a:
		HAL_UART_Transmit(&huart6,(uint8_t*) "$T,RFG READY           \r", 24, 10);
		break;
	case 0xff:
		HAL_UART_Transmit(&huart6,(uint8_t*) "$T,FF                  \r", 24, 10);
		break;
	}
	HAL_Delay(delayLine);

	//Line 2
	HAL_UART_Transmit(&huart6,(uint8_t*) "$G,2,1\r", 7, 10);
	if(pbtempbuff[0x08] == 0x0f)
	{
		char pulDutyHead[] = "$T,PUL.SET DUT:";
		char pulDutyEnd[] = "\ %\r";
		char pulDutyByte[6], *p;
		sprintf(pulDutyByte, "0x%02X%02X", 0x00, pbtempbuff[0x09]);
		int pulDutyInt = strtol(pulDutyByte, &p, 16);
		char pulDutyStr[7];
		snprintf(pulDutyStr, sizeof(pulDutyStr), "%6d", pulDutyInt);
		char headValue[21];
		ConcatArr(pulDutyHead, 15, pulDutyStr, 6, headValue);
		char pulDutyPrint[24];
		ConcatArr(headValue, 21, pulDutyEnd, 3, pulDutyPrint);
		HAL_UART_Transmit(&huart6, pulDutyPrint, 24, 10);
	}
	else
	{
		char setPowHead[] = "$T,NOR.SET PWR:";
		char setPowEnd[] = "\ W\r";
		char setPowByte[10], *p;
		sprintf(setPowByte, "0x%02X%02X%02X%02X", pbtempbuff[0x14], pbtempbuff[0x15], pbtempbuff[0x16], pbtempbuff[0x17]);
		int setPowInt = strtol(setPowByte, &p, 16);
		char setPowStr[7];
		snprintf(setPowStr, sizeof(setPowStr), "%6d", setPowInt);
		char headValue[21];
		ConcatArr(setPowHead, 15, setPowStr, 6, headValue);
		char setPowPrint[24];
		ConcatArr(headValue, 21, setPowEnd, 3, setPowPrint);
		HAL_UART_Transmit(&huart6, setPowPrint, 24, 10);
	}
	HAL_Delay(delayLine);


	//Line 3
	HAL_UART_Transmit(&huart6,(uint8_t*) "$G,3,1\r", 7, 10);
	char dlvPowHead[] = "$T,    DLV PWR:";
	char dlvPowEnd[] = "\ W\r";
	char dlvPowByte[10], *q;
	sprintf(dlvPowByte, "0x%02X%02X%02X%02X", pbtempbuff[0x10], pbtempbuff[0x11], pbtempbuff[0x12], pbtempbuff[0x13]);
	int dlvPowInt = strtol(dlvPowByte, &q, 16);
	char dlvPowStr[7];
	snprintf(dlvPowStr, sizeof(dlvPowStr), "%6d", dlvPowInt);
	char dlvHeadValue[21];
	ConcatArr(dlvPowHead, 15, dlvPowStr, 6, dlvHeadValue);
	char dlvPowPrint[24];
	ConcatArr(dlvHeadValue, 21, dlvPowEnd, 3, dlvPowPrint);
	HAL_UART_Transmit(&huart6, dlvPowPrint, 24, 10);
	HAL_Delay(delayLine);

	//Line 4
	HAL_UART_Transmit(&huart6,(uint8_t*) "$G,4,1\r", 7, 10);
	switch (pbtempbuff[0x3d])
	{
	case 0x00:
		HAL_UART_Transmit(&huart6,(uint8_t*) "$T,NONE                \r", 24, 10);
		break;
	case 0x01:
		HAL_UART_Transmit(&huart6,(uint8_t*) "$T,OVER POWER          \r", 24, 10);
		break;
	case 0x02:
		HAL_UART_Transmit(&huart6,(uint8_t*) "$T,OVER RUN TIME       \r", 24, 10);
		break;
	case 0x03:
		HAL_UART_Transmit(&huart6,(uint8_t*) "$T,CURRENT FAULT       \r", 24, 10);
		break;
	case 0x04:
		HAL_UART_Transmit(&huart6,(uint8_t*) "$T,FAN FAULT           \r", 24, 10);
		break;
	case 0x05:
		HAL_UART_Transmit(&huart6,(uint8_t*) "$T,HW FAULT            \r", 24, 10);
		break;
	case 0x06:
		HAL_UART_Transmit(&huart6,(uint8_t*) "$T,OUT OF REGULATION   \r", 24, 10);
		break;
	case 0x07:
		HAL_UART_Transmit(&huart6,(uint8_t*) "$T,NO MAIN AC          \r", 24, 10);
		break;
	case 0x08:
		HAL_UART_Transmit(&huart6,(uint8_t*) "$T,DISCHAR FAILED      \r", 24, 10);
		break;
	case 0x10:
		HAL_UART_Transmit(&huart6,(uint8_t*) "$T,MULTIPLE            \r", 24, 10);
		break;
	case 0xff:
		HAL_UART_Transmit(&huart6,(uint8_t*) "$T,FF                  \r", 24, 10);
		break;
	}
	HAL_UART_Transmit(&huart6,(uint8_t*) "$B,0\r", 5, 10);
	HAL_Delay(delayLine);

}

void ConcatArr(char arr1[], int n1, char arr2[], int n2, char arr3[])
{
	int n3 = n1+n2;
	int i,j;
	for(i = 0; i < n1; i++)
	{
		arr3[i] = arr1[i];
	}
	for(i = 0, j = n1; j < n3 && i < n2; i++, j++)
	{
		arr3[j] = arr2[i];
	}
}

char intToAscii(int number)
{
   return '0' + number;
}
