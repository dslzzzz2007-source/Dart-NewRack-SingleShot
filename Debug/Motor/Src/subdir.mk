################################################################################
# Automatically-generated file. Do not edit!
# Toolchain: GNU Tools for STM32 (11.3.rel1)
################################################################################

# Add inputs and outputs from these tool invocations to the build variables 
C_SRCS += \
../Motor/Src/HW_can.c \
../Motor/Src/HW_dbus.c \
../Motor/Src/M_Motor.c \
../Motor/Src/Servo.c \
../Motor/Src/StepMotor.c 

OBJS += \
./Motor/Src/HW_can.o \
./Motor/Src/HW_dbus.o \
./Motor/Src/M_Motor.o \
./Motor/Src/Servo.o \
./Motor/Src/StepMotor.o 

C_DEPS += \
./Motor/Src/HW_can.d \
./Motor/Src/HW_dbus.d \
./Motor/Src/M_Motor.d \
./Motor/Src/Servo.d \
./Motor/Src/StepMotor.d 


# Each subdirectory must supply rules for building sources it contributes
Motor/Src/%.o Motor/Src/%.su Motor/Src/%.cyclo: ../Motor/Src/%.c Motor/Src/subdir.mk
	arm-none-eabi-gcc "$<" -mcpu=cortex-m4 -std=gnu11 -g3 -DDEBUG -DUSE_HAL_DRIVER -DSTM32F427xx -c -I../Core/Inc -I../Drivers/STM32F4xx_HAL_Driver/Inc -I../Drivers/STM32F4xx_HAL_Driver/Inc/Legacy -I../Drivers/CMSIS/Device/ST/STM32F4xx/Include -I../Drivers/CMSIS/Include -I"D:/stm32cubeIDE/workspace/dartrack1/imu/Inc" -I"D:/stm32cubeIDE/workspace/dartrack1/Motor/Inc" -I"D:/stm32cubeIDE/workspace/dartrack1/launch/Inc" -O0 -ffunction-sections -fdata-sections -Wall -fstack-usage -fcyclomatic-complexity -MMD -MP -MF"$(@:%.o=%.d)" -MT"$@" --specs=nano.specs -mfpu=fpv4-sp-d16 -mfloat-abi=hard -mthumb -o "$@"

clean: clean-Motor-2f-Src

clean-Motor-2f-Src:
	-$(RM) ./Motor/Src/HW_can.cyclo ./Motor/Src/HW_can.d ./Motor/Src/HW_can.o ./Motor/Src/HW_can.su ./Motor/Src/HW_dbus.cyclo ./Motor/Src/HW_dbus.d ./Motor/Src/HW_dbus.o ./Motor/Src/HW_dbus.su ./Motor/Src/M_Motor.cyclo ./Motor/Src/M_Motor.d ./Motor/Src/M_Motor.o ./Motor/Src/M_Motor.su ./Motor/Src/Servo.cyclo ./Motor/Src/Servo.d ./Motor/Src/Servo.o ./Motor/Src/Servo.su ./Motor/Src/StepMotor.cyclo ./Motor/Src/StepMotor.d ./Motor/Src/StepMotor.o ./Motor/Src/StepMotor.su

.PHONY: clean-Motor-2f-Src

