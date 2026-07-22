################################################################################
# Automatically-generated file. Do not edit!
# Toolchain: GNU Tools for STM32 (10.3-2021.10)
################################################################################

# Add inputs and outputs from these tool invocations to the build variables 
C_SRCS += \
../Application/Src/dth22.c \
../Application/Src/lcd.c \
../Application/Src/rs232_application.c 

OBJS += \
./Application/Src/dth22.o \
./Application/Src/lcd.o \
./Application/Src/rs232_application.o 

C_DEPS += \
./Application/Src/dth22.d \
./Application/Src/lcd.d \
./Application/Src/rs232_application.d 


# Each subdirectory must supply rules for building sources it contributes
Application/Src/%.o Application/Src/%.su: ../Application/Src/%.c Application/Src/subdir.mk
	arm-none-eabi-gcc "$<" -mcpu=cortex-m4 -std=gnu11 -g3 -DDEBUG -DUSE_HAL_DRIVER -DSTM32F446xx -DSTM32_THREAD_SAFE_STRATEGY=2 -c -I../Core/Inc -I../Drivers/STM32F4xx_HAL_Driver/Inc -I../Drivers/STM32F4xx_HAL_Driver/Inc/Legacy -I../Drivers/CMSIS/Device/ST/STM32F4xx/Include -I../Drivers/CMSIS/Include -I../Core/ThreadSafe -I"E:/[En2Core]MCU_RS232_Humidity/MCU_RS232_Humidity/Application/Inc" -O0 -ffunction-sections -fdata-sections -Wall -fstack-usage -MMD -MP -MF"$(@:%.o=%.d)" -MT"$@" --specs=nano.specs -mfpu=fpv4-sp-d16 -mfloat-abi=hard -mthumb -o "$@"

clean: clean-Application-2f-Src

clean-Application-2f-Src:
	-$(RM) ./Application/Src/dth22.d ./Application/Src/dth22.o ./Application/Src/dth22.su ./Application/Src/lcd.d ./Application/Src/lcd.o ./Application/Src/lcd.su ./Application/Src/rs232_application.d ./Application/Src/rs232_application.o ./Application/Src/rs232_application.su

.PHONY: clean-Application-2f-Src

