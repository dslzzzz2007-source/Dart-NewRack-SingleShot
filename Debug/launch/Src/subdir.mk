################################################################################
# Automatically-generated file. Do not edit!
# Toolchain: GNU Tools for STM32 (11.3.rel1)
################################################################################

# Add inputs and outputs from these tool invocations to the build variables 
C_SRCS += \
../launch/Src/launch.c 

OBJS += \
./launch/Src/launch.o 

C_DEPS += \
./launch/Src/launch.d 


# Each subdirectory must supply rules for building sources it contributes
launch/Src/%.o launch/Src/%.su launch/Src/%.cyclo: ../launch/Src/%.c launch/Src/subdir.mk
	arm-none-eabi-gcc "$<" -mcpu=cortex-m4 -std=gnu11 -g3 -DDEBUG -DUSE_HAL_DRIVER -DSTM32F427xx -c -I../Core/Inc -I../Drivers/STM32F4xx_HAL_Driver/Inc -I../Drivers/STM32F4xx_HAL_Driver/Inc/Legacy -I../Drivers/CMSIS/Device/ST/STM32F4xx/Include -I../Drivers/CMSIS/Include -I"D:/stm32cubeIDE/workspace/dartrack1/imu/Inc" -I"D:/stm32cubeIDE/workspace/dartrack1/Motor/Inc" -I"D:/stm32cubeIDE/workspace/dartrack1/launch/Inc" -O0 -ffunction-sections -fdata-sections -Wall -fstack-usage -fcyclomatic-complexity -MMD -MP -MF"$(@:%.o=%.d)" -MT"$@" --specs=nano.specs -mfpu=fpv4-sp-d16 -mfloat-abi=hard -mthumb -o "$@"

clean: clean-launch-2f-Src

clean-launch-2f-Src:
	-$(RM) ./launch/Src/launch.cyclo ./launch/Src/launch.d ./launch/Src/launch.o ./launch/Src/launch.su

.PHONY: clean-launch-2f-Src

