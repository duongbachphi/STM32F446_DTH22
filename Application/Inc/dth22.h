/*
 * dth22.h
 *
 *  Created on: Sep 23, 2022
 *      Author: BACHPHI
 */

#ifndef INC_DTH22_H_
#define INC_DTH22_H_

#include "main.h"
#include "stm32f4xx_hal.h"


#define DHT22_PORT GPIOG
#define DHT22_PIN GPIO_PIN_2


//Functions
void microDelay (uint16_t delay);

uint8_t DHT22_Start (void);

void Update_DTH22(void);

#endif /* INC_DTH22_H_ */


