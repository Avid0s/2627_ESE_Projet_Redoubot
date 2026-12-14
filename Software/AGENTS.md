# Redoubot Firmware (`IOC_Redoubot`)

Project context and conventions for the **Redoubot** embedded firmware (`STM32G431xx`, C11).

## Build System

- **Toolchain**: `cmake` + `Ninja` + `arm-none-eabi-gcc` (configured via `CMakePresets.json` and `cmake/gcc-arm-none-eabi.cmake`).
- **Configure & Build**:
  - Debug: `cmake --preset Debug` then `cmake --build --preset Debug` (outputs to `build/Debug/`)
  - Release: `cmake --preset Release` then `cmake --build --preset Release` (outputs to `build/Release/`)
- **Adding Files**:
  - Register new `.c` files in `CMakeLists.txt` under `target_sources(${CMAKE_PROJECT_NAME} PRIVATE ...)`.
  - Register new header directories in `CMakeLists.txt` under `target_include_directories(${CMAKE_PROJECT_NAME} PRIVATE ...)`.
  - **Do not** manually edit `cmake/stm32cubemx/CMakeLists.txt` — it is managed by STM32CubeMX.

## Architecture & Directory Layout

- `Core/`, `Drivers/`, `cmake/stm32cubemx/`, `IOC_Redoubot.ioc`: STM32CubeMX-generated HAL, startup, and peripheral initialization (`Core/Inc/FreeRTOSConfig.h` and `Core/Src/stm32g4xx_hal_timebase_tim.c` configure `TIM6` as the HAL 1 ms timebase so `SysTick` is dedicated to FreeRTOS).
  - When editing CubeMX-generated files (such as `Core/Src/main.c` or `Core/Inc/main.h`), **always** place custom code inside `/* USER CODE BEGIN ... */` and `/* USER CODE END ... */` blocks so CubeMX regeneration preserves it.
- `Middlewares/Third_Party/FreeRTOS/Source/`: Native FreeRTOS V10.3.1 kernel (`ARM_CM4F` port, `heap_4`, without CMSIS-RTOS wrappers).
- `Lowlevel/`: Hardware-specific low-level drivers (`Servo/`, `driver/`, `encoder/`, `mpu6050/`, `APDS9960/`, `tof/`, `tof_scan/`, `bq25896/`, `fuel_gauge/`, `dfplayer/`).
- `bsp/`: Board Support Package (`bsp/bsp.c`, `bsp/bsp.h`) abstracting hardware subsystems:
  - `bsp/motion/` — motors, encoders, servos, IMU (`bsp_motion.c/.h`)
  - `bsp/sensors/` — ToF and APDS9960 sensors (`bsp_sensors.c/.h`)
  - `bsp/power/` — BQ25896 charger/OTG and BQ27220 fuel gauge (`bsp_power.c/.h`)
  - `bsp/IO/` — NeoPixel LEDs and DFPlayer audio (`bsp_io.c/.h`)
- `app/`: High-level robot application logic (`app/app.c`, `app/app.h`, `app/app_io/`, `app/app_motion/`, `app/app_sensors/`, `app/app_power/`, `app/app_test/`).

## Hardware & Pinout Reference (`Core/Inc/main.h`)

- **MCU**: `STM32G431xx` (`USE_HAL_DRIVER`, `STM32G431xx`)
- **Peripherals initialized in `main.c`**: `I2C1`, `I2C3`, `TIM1`, `TIM2`, `TIM3` (+ `DMA` on `TIM3_CH1`), `TIM4`, `TIM15`, `USART1`, `USART2`, `USART3`.
- **Motors, Encoders & Servos**:
  - Left motor: `PWM1_ML` (`PA8`), `PWM2_ML` (`PA9`)
  - Right motor: `PWM1_MR` (`PA10`), `PWM2_MR` (`PA11`)
  - Driver sleep: `GPIO_NSLEEP` (`PB13`)
  - Encoders: `ENCODER1A`/`1B` (`PA0`/`PA1`), `ENCODER2A`/`2B` (`PB6`/`PB7`)
  - Servos: `SERVOR` (`PA2`), `SERVOL` (`PA3`)
- **LEDs**:
  - NeoPixel ring (12 LEDs): `PWM_NEOPIXEL` (`PA6`, `TIM3_CH1` + DMA)
- **Sensors & I2C**:
  - Shared I2C bus pins: `SCL_MPU_TOF_ADA` (`PC8`), `SDA_MPU_TOF_ADA` (`PC9`)
  - ToF: `GPIO_TOF` (`PC10`), `XSHUT_TOF` (`PB5`)
  - ADA interrupt: `INT_ADA` (`PA15`)
- **Communications & Audio**:
  - ST-Link UART: `STLINK_TX` (`PC4`), `STLINK_RX` (`PC5`)
  - HM-10 BLE: `TXD_HM10` (`PB4`), `RXD_HM10` (`PB3`), `STATE_HM10` (`PC13`), `BRK_HM10` (`PB12`)
  - DFPlayer: `RX_DF` (`PB10`), `TX_DF` (`PB11`), `GPIO_BUSY` (`PB0`)
- **Power**:
  - `GPIO_PWR_INT` (`PB14`), `GPOUT_FG` (`PB15`), `GPIO_OTG_EN` (`PD2`)

## Coding Conventions

- Keep layer boundaries clean: `app/` calls `bsp/`, `bsp/` calls `Lowlevel/` and STM32 HAL.
- Use native FreeRTOS APIs (`FreeRTOS.h`, `task.h`, `semphr.h`, `vTaskDelayUntil`, `xSemaphoreTake`) — no CMSIS-RTOS wrappers. Shared `hi2c3` accesses are protected by `bsp_i2c3_lock()` / `bsp_i2c3_unlock()`.
- Prefer non-blocking / DMA / interrupt-driven drivers where timing matters (e.g., `Neo_Show()` uses DMA and returns `HAL_BUSY` if a transfer is still in flight).
- Keep `AGENTS.md` updated when adding new modules, BSP subsystems, or changing build/hardware configuration.
