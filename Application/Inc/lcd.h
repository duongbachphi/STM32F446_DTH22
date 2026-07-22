/*
 * lcd.h
 *
 *  Created on: Nov 10, 2021
 *      Author: BACHPHI
 */

#ifndef INC_LCD_H_
#define INC_LCD_H_

#include "main.h"
#include "stm32f4xx_hal.h"

void InitializeLCD(void);

void PrintStartMessage(void);

void UpdateLCD(void);

void ConcatArr(char arr1[], int n1, char arr2[], int n2, char arr3[]);

char intToAscii(int number);

#endif /* INC_LCD_H_ */
