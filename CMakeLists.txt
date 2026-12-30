# =====================================================================
#  Sentry_BoradControl — CLion 工程 (STM32F407IGH6, Cortex-M4 + FPU)
#  由 Keil MDK 工程迁移而来，用于 CLion 编译 / 烧录 / 调试
#  说明：本文件只服务于 CLion，不改变原 Keil 工程
# =====================================================================
cmake_minimum_required(VERSION 3.20)

# 裸机目标：必须在 project() 之前声明，否则 CMake 会用宿主系统(Windows)的方式测试编译器
set(CMAKE_SYSTEM_NAME Generic)
set(CMAKE_SYSTEM_PROCESSOR arm)
# 编译器检查只编译成静态库，不做可执行链接（ARM 裸机无系统启动代码）
set(CMAKE_TRY_COMPILE_TARGET_TYPE STATIC_LIBRARY)

# 强制使用 ARM 交叉编译器：
# CLion 的 CMake profile 若未选 ARM-GCC 工具链，会默认传入本机编译器(MinGW 等)导致编译失败，
# 这里检测到编译器不是 arm-none-eabi 就强制切到本机 STM32CubeCLT 自带的 ARM GCC。
# （若工具链路径不同，改下面三行路径即可）
if(NOT CMAKE_C_COMPILER MATCHES "arm-none-eabi")
    set(CMAKE_C_COMPILER   "C:/Users/HP/Desktop/STM32CubeCLT_1.20.0/GNU-tools-for-STM32/bin/arm-none-eabi-gcc.exe"  CACHE FILEPATH "C compiler"    FORCE)
    set(CMAKE_ASM_COMPILER "C:/Users/HP/Desktop/STM32CubeCLT_1.20.0/GNU-tools-for-STM32/bin/arm-none-eabi-gcc.exe"  CACHE FILEPATH "ASM compiler"  FORCE)
    set(CMAKE_CXX_COMPILER "C:/Users/HP/Desktop/STM32CubeCLT_1.20.0/GNU-tools-for-STM32/bin/arm-none-eabi-g++.exe" CACHE FILEPATH "C++ compiler"  FORCE)
endif()

project(Sentry_BoradControl C ASM)

set(CMAKE_C_STANDARD 11)
set(CMAKE_C_STANDARD_REQUIRED ON)

if(NOT CMAKE_BUILD_TYPE)
    set(CMAKE_BUILD_TYPE Debug)
endif()

# ---------------------------------------------------------------
# CPU 选项：Cortex-M4 + 单精度硬件浮点 (FPU)
# ---------------------------------------------------------------
set(CPU_FLAGS
    -mcpu=cortex-m4
    -mthumb
    -mfpu=fpv4-sp-d16
    -mfloat-abi=hard
)
set(CMAKE_ASM_FLAGS "${CMAKE_ASM_FLAGS} ${CPU_FLAGS}")

# 命令行编译兜底：若 objcopy 未指定则自动查找
if(NOT CMAKE_OBJCOPY)
    find_program(CMAKE_OBJCOPY arm-none-eabi-objcopy)
endif()
# 从 C 编译器推导 objcopy 完整路径（用于生成 .hex/.bin，避免裸命令名被误解析）
get_filename_component(_TOOLCHAIN_BIN_DIR "${CMAKE_C_COMPILER}" DIRECTORY)
if(WIN32)
    set(ARM_OBJCOPY "${_TOOLCHAIN_BIN_DIR}/arm-none-eabi-objcopy.exe")
else()
    set(ARM_OBJCOPY "${_TOOLCHAIN_BIN_DIR}/arm-none-eabi-objcopy")
endif()

# ---------------------------------------------------------------
# 启动文件（GCC 版本，与 Keil 的 MDK-ARM/startup_*.s 对应）
# ---------------------------------------------------------------
set(STARTUP_FILE "Drivers/CMSIS/Device/ST/STM32F4xx/Source/Templates/gcc/startup_stm32f407xx.s")

# ---------------------------------------------------------------
# Core 源文件（对应 Keil 的 Application/User/Core + Drivers/CMSIS）
# ---------------------------------------------------------------
set(CORE_SOURCES
    Core/Src/main.c
    Core/Src/gpio.c
    Core/Src/freertos.c
    Core/Src/can.c
    Core/Src/dma.c
    Core/Src/spi.c
    Core/Src/tim.c
    Core/Src/usart.c
    Core/Src/stm32f4xx_it.c
    Core/Src/stm32f4xx_hal_msp.c
    Core/Src/stm32f4xx_hal_timebase_tim.c
    Core/Src/system_stm32f4xx.c
)

# ---------------------------------------------------------------
# HAL 驱动源文件
# ---------------------------------------------------------------
set(HAL_SOURCES
    Drivers/STM32F4xx_HAL_Driver/Src/stm32f4xx_hal.c
    Drivers/STM32F4xx_HAL_Driver/Src/stm32f4xx_hal_can.c
    Drivers/STM32F4xx_HAL_Driver/Src/stm32f4xx_hal_cortex.c
    Drivers/STM32F4xx_HAL_Driver/Src/stm32f4xx_hal_dma.c
    Drivers/STM32F4xx_HAL_Driver/Src/stm32f4xx_hal_dma_ex.c
    Drivers/STM32F4xx_HAL_Driver/Src/stm32f4xx_hal_exti.c
    Drivers/STM32F4xx_HAL_Driver/Src/stm32f4xx_hal_flash.c
    Drivers/STM32F4xx_HAL_Driver/Src/stm32f4xx_hal_flash_ex.c
    Drivers/STM32F4xx_HAL_Driver/Src/stm32f4xx_hal_flash_ramfunc.c
    Drivers/STM32F4xx_HAL_Driver/Src/stm32f4xx_hal_gpio.c
    Drivers/STM32F4xx_HAL_Driver/Src/stm32f4xx_hal_pwr.c
    Drivers/STM32F4xx_HAL_Driver/Src/stm32f4xx_hal_pwr_ex.c
    Drivers/STM32F4xx_HAL_Driver/Src/stm32f4xx_hal_rcc.c
    Drivers/STM32F4xx_HAL_Driver/Src/stm32f4xx_hal_rcc_ex.c
    Drivers/STM32F4xx_HAL_Driver/Src/stm32f4xx_hal_spi.c
    Drivers/STM32F4xx_HAL_Driver/Src/stm32f4xx_hal_tim.c
    Drivers/STM32F4xx_HAL_Driver/Src/stm32f4xx_hal_tim_ex.c
    Drivers/STM32F4xx_HAL_Driver/Src/stm32f4xx_hal_uart.c
)

# ---------------------------------------------------------------
# FreeRTOS 源文件（注意：port 使用 GCC 版本，替换 Keil 的 RVDS 版本）
# ---------------------------------------------------------------
set(FREERTOS_SOURCES
    Middlewares/Third_Party/FreeRTOS/Source/croutine.c
    Middlewares/Third_Party/FreeRTOS/Source/event_groups.c
    Middlewares/Third_Party/FreeRTOS/Source/list.c
    Middlewares/Third_Party/FreeRTOS/Source/queue.c
    Middlewares/Third_Party/FreeRTOS/Source/stream_buffer.c
    Middlewares/Third_Party/FreeRTOS/Source/tasks.c
    Middlewares/Third_Party/FreeRTOS/Source/timers.c
    Middlewares/Third_Party/FreeRTOS/Source/CMSIS_RTOS_V2/cmsis_os2.c
    Middlewares/Third_Party/FreeRTOS/Source/portable/MemMang/heap_4.c
    Middlewares/Third_Party/FreeRTOS/Source/portable/GCC/ARM_CM4F/port.c
)

# ---------------------------------------------------------------
# 用户自定义代码 (USER_ALL)
# ---------------------------------------------------------------
set(USER_SOURCES
    USER_ALL/controller/pid.c
    USER_ALL/controller/4310_control.c
    USER_ALL/controller/control_3508.c
    USER_ALL/application/apply_4310.c
    USER_ALL/application/RC_control.c
    USER_ALL/application/rc_dbus.c
    USER_ALL/application/chassis_control.c
    USER_ALL/application/limit_power_control.c
    USER_ALL/application/chassis_angle_calculation.c
    USER_ALL/application/soft_start.c
    USER_ALL/Bsp/bsp_can.c
    USER_ALL/Bsp/bsp_dji.c
    USER_ALL/Task/receive_Task.c
    USER_ALL/Task/chasis_task.c
    USER_ALL/Task/nav_task.c
    USER_ALL/Task/Judging_System_Task.c
    USER_ALL/Task/auto_chassis_task.c
    USER_ALL/BMI088_use/BMI088.c
    USER_ALL/BMI088_use/BMI088Middleware.c
    USER_ALL/BMI088_use/bsp_dwt.c
    USER_ALL/Judging_System/Judging_System_Bsp.c
    USER_ALL/Judging_System/Judging_System_Handler.c
    USER_ALL/Judging_System/RingBuffer.c
)

# ---------------------------------------------------------------
# CMSIS-DSP：Keil 里链接的是 arm_cortexM4lf_math.lib（ARMCC 格式，GCC 无法用），
# 这里改为直接编译 USER_ALL/DSP/Source 下的源码 + 顶层 arm_sin_cos.c
# ---------------------------------------------------------------
file(GLOB_RECURSE DSP_SOURCES CONFIGURE_DEPENDS "${CMAKE_SOURCE_DIR}/USER_ALL/DSP/Source/*.c")
# 排除聚合文件（XXXFunctions.c / CommonTables.c 等，它们 #include 了单个函数文件，会造成重复定义）
list(FILTER DSP_SOURCES EXCLUDE REGEX "[^/]*Functions[^/]*\\.c$")
list(FILTER DSP_SOURCES EXCLUDE REGEX "[^/]*CommonTables[^/]*\\.c$")
# 顶层 USER_ALL/DSP/arm_sin_cos.c 与 Source/ControllerFunctions/arm_sin_cos_f32.c 相同，无需重复编译

set(SOURCES
    ${STARTUP_FILE}
    ${CORE_SOURCES}
    ${HAL_SOURCES}
    ${FREERTOS_SOURCES}
    ${USER_SOURCES}
    ${DSP_SOURCES}
)

add_executable(${PROJECT_NAME} ${SOURCES})

# ---------------------------------------------------------------
# 头文件包含路径（与 Keil 的 IncludePath 一一对应，FreeRTOS port 换成 GCC 路径）
# ---------------------------------------------------------------
target_include_directories(${PROJECT_NAME} PRIVATE
    Core/Inc
    Drivers/STM32F4xx_HAL_Driver/Inc
    Drivers/STM32F4xx_HAL_Driver/Inc/Legacy
    Drivers/CMSIS/Device/ST/STM32F4xx/Include
    Drivers/CMSIS/Include
    USER_ALL/application
    USER_ALL/Bsp
    USER_ALL/controller
    USER_ALL/Task
    USER_ALL/BMI088_use
    USER_ALL/Judging_System
    USER_ALL/DSP
    USER_ALL/DSP/Include
    USER_ALL/DSP/Include/dsp
    USER_ALL/DSP/Source
    Middlewares/Third_Party/FreeRTOS/Source/include
    Middlewares/Third_Party/FreeRTOS/Source/CMSIS_RTOS_V2
    Middlewares/Third_Party/FreeRTOS/Source/portable/GCC/ARM_CM4F
)

# ---------------------------------------------------------------
# 宏定义（与 Keil 的 Define 对应，另加 DSP 的 ARM_MATH_CM4）
# ---------------------------------------------------------------
target_compile_definitions(${PROJECT_NAME} PRIVATE
    USE_HAL_DRIVER
    STM32F407xx
    ARM_MATH_CM4
)

# ---------------------------------------------------------------
# 编译选项
# ---------------------------------------------------------------
target_compile_options(${PROJECT_NAME} PRIVATE
    ${CPU_FLAGS}
    -fdata-sections
    -ffunction-sections
    -Wall -Wextra -Wno-unused-parameter
    $<$<CONFIG:Debug>:-O0 -g>
    $<$<CONFIG:Release>:-O2>
)

# ---------------------------------------------------------------
# 链接选项
# ---------------------------------------------------------------
target_link_options(${PROJECT_NAME} PRIVATE
    ${CPU_FLAGS}
    -T${CMAKE_SOURCE_DIR}/STM32F407IGHx_FLASH.ld
    -Wl,--gc-sections
    -Wl,-Map=${PROJECT_NAME}.map
    --specs=nano.specs
    --specs=nosys.specs
    -Wl,--print-memory-usage
)

# 数学库（tanhf/sqrtf 等）需在目标文件之后链接，故用 link_libraries 而非 link_options
target_link_libraries(${PROJECT_NAME} PRIVATE m)

# ---------------------------------------------------------------
# 构建后自动生成 .hex / .bin（方便用 STM32CubeProgrammer 等工具烧录）
# ---------------------------------------------------------------
add_custom_command(TARGET ${PROJECT_NAME} POST_BUILD
    COMMAND ${ARM_OBJCOPY} -O ihex $<TARGET_FILE:${PROJECT_NAME}> ${PROJECT_NAME}.hex
    COMMAND ${ARM_OBJCOPY} -O binary $<TARGET_FILE:${PROJECT_NAME}> ${PROJECT_NAME}.bin
    COMMENT "Generating .hex and .bin"
)
