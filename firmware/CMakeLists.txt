cmake_minimum_required(VERSION 3.22)

if(NOT CMAKE_TOOLCHAIN_FILE)
    set(CMAKE_TOOLCHAIN_FILE ${CMAKE_CURRENT_SOURCE_DIR}/cmake/gcc-arm-none-eabi.cmake)
endif()
if(NOT CMAKE_BUILD_TYPE)
    set(CMAKE_BUILD_TYPE Debug)
endif()

project(imugps2can C ASM)
set(CMAKE_C_STANDARD 11)
set(CMAKE_EXPORT_COMPILE_COMMANDS ON)

set(LINKER_SCRIPT ${CMAKE_CURRENT_SOURCE_DIR}/STM32F303K8TX_FLASH.ld)

# --- HAL de ST (solo los modulos habilitados en stm32f3xx_hal_conf.h generan codigo)
file(GLOB HAL_SOURCES
    ${CMAKE_CURRENT_SOURCE_DIR}/Drivers/STM32F3xx_HAL_Driver/Src/stm32f3xx_hal*.c)

add_library(stm32_hal STATIC ${HAL_SOURCES})
target_include_directories(stm32_hal PUBLIC
    Core/Inc
    Drivers/STM32F3xx_HAL_Driver/Inc
    Drivers/CMSIS/Device/ST/STM32F3xx/Include
    Drivers/CMSIS/Include)
target_compile_definitions(stm32_hal PUBLIC STM32F303x8 USE_HAL_DRIVER)
# El codigo de ST no es nuestro: no ensuciar la salida con sus avisos.
target_compile_options(stm32_hal PRIVATE -w)

# --- Aplicacion
add_executable(${PROJECT_NAME}
    Core/Startup/startup_stm32f303x8.s
    Core/Src/system_stm32f3xx.c
    Core/Src/stm32f3xx_it.c
    Core/Src/syscalls.c
    Core/Src/led.c
    Core/Src/bmi088.c
    Core/Src/swo.c
    Core/Src/gps_nmea.c
    Core/Src/gps.c
    Core/Src/gps_telemetry.c
    Core/Src/can_bus.c
    Core/Src/telemetry.c
    Core/Src/attitude.c
    Core/Src/lpf.c
    Core/Src/mount_cal.c
    Core/Src/settings.c
    Core/Src/main.c)

target_link_libraries(${PROJECT_NAME} PRIVATE stm32_hal m)
target_compile_options(${PROJECT_NAME} PRIVATE $<$<COMPILE_LANGUAGE:C>:-Werror>)
target_link_options(${PROJECT_NAME} PRIVATE
    -T${LINKER_SCRIPT}
    -Wl,-Map=${PROJECT_NAME}.map,--cref)
set_target_properties(${PROJECT_NAME} PROPERTIES LINK_DEPENDS ${LINKER_SCRIPT})

add_custom_command(TARGET ${PROJECT_NAME} POST_BUILD
    COMMAND ${CMAKE_OBJCOPY} -O ihex   $<TARGET_FILE:${PROJECT_NAME}> ${PROJECT_NAME}.hex
    COMMAND ${CMAKE_OBJCOPY} -O binary $<TARGET_FILE:${PROJECT_NAME}> ${PROJECT_NAME}.bin
    COMMAND ${CMAKE_SIZE} $<TARGET_FILE:${PROJECT_NAME}>
    COMMENT "Generando .hex y .bin")

# --- Grabar con OpenOCD + ST-Link:  cmake --build build --target flash
find_program(OPENOCD openocd)
if(OPENOCD)
    add_custom_target(flash
        COMMAND ${OPENOCD} -f interface/stlink.cfg -f target/stm32f3x.cfg
                -c "program $<TARGET_FILE:${PROJECT_NAME}> verify reset exit"
        DEPENDS ${PROJECT_NAME}
        USES_TERMINAL)
endif()
