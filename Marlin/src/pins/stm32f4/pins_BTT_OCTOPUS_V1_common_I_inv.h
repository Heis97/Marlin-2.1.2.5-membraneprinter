/**
 * Marlin 3D Printer Firmware
 * Copyright (c) 2021 MarlinFirmware [https://github.com/MarlinFirmware/Marlin]
 *
 * Based on Sprinter and grbl.
 * Copyright (c) 2011 Camiel Gubbels / Erik van der Zalm
 *
 * This program is free software: you can redistribute it and/or modify
 * it under the terms of the GNU General Public License as published by
 * the Free Software Foundation, either version 3 of the License, or
 * (at your option) any later version.
 *
 * This program is distributed in the hope that it will be useful,
 * but WITHOUT ANY WARRANTY; without even the implied warranty of
 * MERCHANTABILITY or FITNESS FOR A PARTICULAR PURPOSE.  See the
 * GNU General Public License for more details.
 *
 * You should have received a copy of the GNU General Public License
 * along with this program.  If not, see <https://www.gnu.org/licenses/>.
 *
 */
#pragma once

#include "env_validate.h"

#define HAS_OTG_USB_HOST_SUPPORT                  // USB Flash Drive support
#define USES_DIAG_JUMPERS

// Onboard I2C EEPROM
#if ANY(NO_EEPROM_SELECTED, I2C_EEPROM)
  #undef NO_EEPROM_SELECTED
  #define I2C_EEPROM
  #define MARLIN_EEPROM_SIZE              0x1000  // 4K (AT24C32)
  #define SOFT_I2C_EEPROM                         // Force the use of Software I2C
  #define I2C_SCL_PIN                       PB8
  #define I2C_SDA_PIN                       PB9
#endif

#define I2C_SCL_PIN                       -1
#define I2C_SDA_PIN                       -1

//----------------------------------------------------------------------------
// Мембранный принтер (обе платы одинаково, см. схему). Разъёмы адаптера идут шлейфом
// на EXP платы «перевёрнуто»: контакт k разъёма = контакт 11−k EXP (5 В ↔ 10, GND ↔ 9).
// Прошивка проверяет каждый пин на -1 и тогда к нему не обращается.
//----------------------------------------------------------------------------
// Разъём servos → EXP2: сервоприводы захвата шприцов (M577 I0..I2) и концевики захвата (шток)
#define SERVO_C1_PIN                       PA6   // servo1   — разъём 10 = EXP2-1
#define SERVO_C2_PIN                       PA5   // servo2   — разъём 9  = EXP2-2
#define SERVO_C3_PIN                       PB1   // servo3   — разъём 8  = EXP2-3

#define SYR_END1_PIN                       PA4   // end_syr1 — разъём 7  = EXP2-4
#define SYR_END2_PIN                       PB2   // end_syr2 — разъём 6  = EXP2-5
#define SYR_END3_PIN                       PA7   // end_syr3 — разъём 5  = EXP2-6
// разъём 4 = EXP2-7 (PC15) — свободен; разъём 3 = EXP2-8 (RESET) — не подключать

// Серво прижима поворотного стола (плата 2): сигнал с Octopus, питание — отдельный BEC 6 В
#if NUM_BOARD == 2
  #define SERVO_C4_PIN                     PA9   // прижим стола 1 — разъём TFT, TX
  #define SERVO_C5_PIN                     PA10  // прижим стола 2 — разъём TFT, RX
  // ШИМ скорости вентиляторов (провод PWM обоих вентиляторов вместе), 25 кГц — разъём RGB, PB10 (TIM2_CH3)
  #define FAN_PWM1_PIN                     PB10
  #define FAN_PWM2_PIN                     -1
#else
  #define SERVO_C4_PIN                     -1
  #define SERVO_C5_PIN                     -1
  #define FAN_PWM1_PIN                     -1
  #define FAN_PWM2_PIN                     -1
#endif

// Лазерная система калибровки сопла: 2 входа (0 = луч перекрыт)
#if ENABLED(MEMBRANE_PRINTER)
  // мембранный принтер, плата 1 (R): разъём BLTouch — там же 5 В и GND для платы лазеров
  #define LASER_END1_PIN                   PB6   // out1 (канал 1, калибровка Z — LASER_Z_INDEX 0)
  #define LASER_END2_PIN                   PB7   // out2
#else
  #define LASER_END1_PIN                   PB8
  #define LASER_END2_PIN                   PB9
#endif
#define LASER_POWER_PIN                    -1

// Датчики головок прежней машины — на Fabion не используются
#define TOOL0_RECOGNISE0_PIN               -1
#define TOOL0_RECOGNISE1_PIN               -1
#define TOOL0_RECOGNISE2_PIN               -1
#define TOOL1_RECOGNISE0_PIN               -1
#define TOOL1_RECOGNISE1_PIN               -1
#define TOOL1_RECOGNISE2_PIN               -1
#define TOOL2_RECOGNISE0_PIN               -1
#define TOOL3_RECOGNISE0_PIN               -1

//#define I2C_SCL_PIN                       PA9
//#define I2C_SDA_PIN                       PA10
// Avoid conflict with TIMER_TONE
#define STEP_TIMER 8

//
// Servos
//
#define SERVO0_PIN                          -1

//
// Trinamic Stallguard pins
//
// Разъём ends → EXP1: концевики по номерам моторов. Входы с подтяжкой к 3,3 В (механика на 2 провода).
// Плата 1 (R): 0 X, 1 Y, 2 Z гол.4, 3 E гол.4, 4 Z гол.5, 5 E гол.5, 6 Z гол.6, 7 E гол.6
// Плата 2 (L): 0 и 1 — два мотора стола, 2 Z гол.1, 3 E гол.1, 4 Z гол.2, 5 E гол.2, 6 Z гол.3, 7 E гол.3
#define X_DIAG_PIN                         PE8   // мотор 0 — X_end, разъём 10 = EXP1-1
#define Y_DIAG_PIN                         PE7   // мотор 1 — Y_end, разъём 9  = EXP1-2
#define Z_DIAG_PIN                         PE9   // мотор 2 — Z_end, разъём 8  = EXP1-3
#define I_DIAG_PIN                         PE10  // мотор 3 — I_end, разъём 7  = EXP1-4
#define J_DIAG_PIN                         PE12  // мотор 4 — J_end, разъём 6  = EXP1-5
#define K_DIAG_PIN                         PE13  // мотор 5 — K_end, разъём 5  = EXP1-6
#define U_DIAG_PIN                         PE14  // мотор 6 — U_end, разъём 4  = EXP1-7
#define E0_DIAG_PIN                        PE15  // мотор 7 — V_end, разъём 3  = EXP1-8


/*#define X_DIAG_PIN                        PE8  // 
#define Y_DIAG_PIN                         PE7   // 
#define Z_DIAG_PIN                         PE9  // 
#define I_DIAG_PIN                         PA6  // 
#define J_DIAG_PIN                         PG12  // 
#define K_DIAG_PIN                         PG13  // 
#define U_DIAG_PIN                         PG14  // 
#define E0_DIAG_PIN                         PG15  // */


//
// Check for additional used endstop pins
//
#if HAS_EXTRA_ENDSTOPS
  #define _ENDSTOP_IS_ANY(ES) X2_USE_ENDSTOP == ES || Y2_USE_ENDSTOP == ES || Z2_USE_ENDSTOP == ES || Z3_USE_ENDSTOP == ES || Z4_USE_ENDSTOP == ES
  #if _ENDSTOP_IS_ANY(_XMIN_) || _ENDSTOP_IS_ANY(_XMAX_)
    #define NEEDS_X_MINMAX
  #endif
  #if _ENDSTOP_IS_ANY(_YMIN_) || _ENDSTOP_IS_ANY(_YMAX_)
    #define NEEDS_Y_MINMAX
  #endif
  #if _ENDSTOP_IS_ANY(_ZMIN_) || _ENDSTOP_IS_ANY(_ZMAX_)
    #define NEEDS_Z_MINMAX
  #endif
  #undef _ENDSTOP_IS_ANY
#endif

//
// Limit Switches
//
#ifdef X_STALL_SENSITIVITY
  #define X_STOP_PIN                  X_DIAG_PIN
  #if X_HOME_TO_MIN
    #define X_MAX_PIN                E0_DIAG_PIN  // E0DET
  #else
    #define X_MIN_PIN                E0_DIAG_PIN  // E0DET
  #endif
#elif ANY(DUAL_X_CARRIAGE, NEEDS_X_MINMAX)
  #ifndef X_MIN_PIN
    #define X_MIN_PIN                 X_DIAG_PIN  // X-STOP
  #endif
  #ifndef X_MAX_PIN
    #define X_MAX_PIN                E0_DIAG_PIN  // E0DET
  #endif
#else
  #define X_STOP_PIN                  X_DIAG_PIN  // X-STOP
#endif

#ifdef Y_STALL_SENSITIVITY
  #define Y_STOP_PIN                  Y_DIAG_PIN
  #if Y_HOME_TO_MIN
    #define Y_MAX_PIN                E1_DIAG_PIN  // E1DET
  #else
    #define Y_MIN_PIN                E1_DIAG_PIN  // E1DET
  #endif
#elif ENABLED(NEEDS_Y_MINMAX)
  #ifndef Y_MIN_PIN
    #define Y_MIN_PIN                 Y_DIAG_PIN  // Y-STOP
  #endif
  #ifndef Y_MAX_PIN
    #define Y_MAX_PIN                E1_DIAG_PIN  // E1DET
  #endif
#else
  #define Y_STOP_PIN                  Y_DIAG_PIN  // Y-STOP
#endif

#ifdef Z_STALL_SENSITIVITY
  #define Z_STOP_PIN                  Z_DIAG_PIN
  #if Z_HOME_TO_MIN
    #define Z_MAX_PIN                E2_DIAG_PIN  // PWRDET
  #else
    #define Z_MIN_PIN                E2_DIAG_PIN  // PWRDET
  #endif
#elif ENABLED(NEEDS_Z_MINMAX)
  #ifndef Z_MIN_PIN
    #define Z_MIN_PIN                 Z_DIAG_PIN  // Z-STOP
  #endif
  #ifndef Z_MAX_PIN
    #define Z_MAX_PIN                E2_DIAG_PIN  // PWRDET
  #endif
#else
  #define Z_STOP_PIN                  Z_DIAG_PIN  // Z-STOP
#endif

//
// Z Probe (when not Z_MIN_PIN)
//
#ifndef Z_MIN_PROBE_PIN
  #define Z_MIN_PROBE_PIN                   -1
#endif
/*#define I_STOP_PIN                  I_DIAG_PIN  
#define J_STOP_PIN                  J_DIAG_PIN
#define K_STOP_PIN                  K_DIAG_PIN
#define U_STOP_PIN                  U_DIAG_PIN
*/
#define I_MIN_PIN                  I_DIAG_PIN  
#define J_MIN_PIN                  J_DIAG_PIN
#define K_MIN_PIN                  K_DIAG_PIN
#define U_MIN_PIN                  U_DIAG_PIN


//
// Probe enable
//
#if ENABLED(PROBE_ENABLE_DISABLE) && !defined(PROBE_ENABLE_PIN)
  #define PROBE_ENABLE_PIN            SERVO0_PIN
#endif
//#define NEEDS_I_MINMAX
//define NEEDS_J_MINMAX
//#define NEEDS_K_MINMAX
//#define NEEDS_U_MINMAX



//
// Filament Runout Sensor
//
/*#define FIL_RUNOUT_PIN                      PG12  // E0DET
#define FIL_RUNOUT2_PIN                     PG13  // E1DET
#define FIL_RUNOUT3_PIN                     PG14  // E2DET
#define FIL_RUNOUT4_PIN                     PG15  // E3DET
*/
//
// Power Supply Control
//
#ifndef PS_ON_PIN
  #define PS_ON_PIN                         PE11  // PS-ON
#endif

//
// Power Loss Detection
//
#ifndef POWER_LOSS_PIN
  #define POWER_LOSS_PIN                    -1   // PWRDET
#endif

//
// Misc. Functions
//
#define LED_PIN                             PA13

//
// Steppers
//
#define X_STEP_PIN                          PF13  // MOTOR 0
#define X_DIR_PIN                           PF12
#define X_ENABLE_PIN                        PF14
#ifndef X_CS_PIN
  #define X_CS_PIN                          PC4
#endif

#define Y_STEP_PIN                          PG0   // MOTOR 1
#define Y_DIR_PIN                           PG1
#define Y_ENABLE_PIN                        PF15
#ifndef Y_CS_PIN
  #define Y_CS_PIN                          PD11
#endif

#define Z_STEP_PIN                          PF11  // MOTOR 2
#define Z_DIR_PIN                           PG3
#define Z_ENABLE_PIN                        PG5
#ifndef Z_CS_PIN
  #define Z_CS_PIN                          PC6
#endif

#define I_STEP_PIN                         PG4   // MOTOR 3
#define I_DIR_PIN                          PC1
#define I_ENABLE_PIN                       PA2
#ifndef I_CS_PIN
  #define I_CS_PIN                         PC7
#endif

#define J_STEP_PIN                         PF9   // MOTOR 4
#define J_DIR_PIN                          PF10
#define J_ENABLE_PIN                       PG2
#ifndef J_CS_PIN
  #define J_CS_PIN                         PF2
#endif

#define K_STEP_PIN                         PC13  // MOTOR 5
#define K_DIR_PIN                          PF0
#define K_ENABLE_PIN                       PF1
#ifndef K_CS_PIN
  #define K_CS_PIN                         PE4
#endif

#define U_STEP_PIN                         PE2   // MOTOR 6
#define U_DIR_PIN                          PE3
#define U_ENABLE_PIN                       PD4
#ifndef U_CS_PIN
  #define U_CS_PIN                         PE1
#endif

#define E0_STEP_PIN                         PE6   // MOTOR 7
#define E0_DIR_PIN                          PA14
#define E0_ENABLE_PIN                       PE0
#ifndef E0_CS_PIN
  #define E0_CS_PIN                         PD3
#endif

  #define X_SERIAL_TX_PIN                   PC4
  #define Y_SERIAL_TX_PIN                   PD11
  #define Z_SERIAL_TX_PIN                   PC6
  #define I_SERIAL_TX_PIN                  PC7
  #define J_SERIAL_TX_PIN                  PF2
  #define K_SERIAL_TX_PIN                  PE4
  #define U_SERIAL_TX_PIN                  PE1
  #define E0_SERIAL_TX_PIN                  PD3


//
// Temperature Sensors
//
#define TEMP_BED_PIN                        PF3   // TB
#define TEMP_1_PIN                          -1   // TH1
#define TEMP_2_PIN                          -1   // TH2
#define TEMP_3_PIN                          -1   // TH3

//
// Heaters / Fans
//
#define HEATER_BED_PIN                   PA1//   PA0 //PA10  // Hotbed
#define HEATER_0_PIN                        PA0 //PA1  // Heater0//PA0
#define HEATER_1_PIN                        -1//PA3   // Heater1
#define HEATER_2_PIN                       -1  // Heater2 PB0   //PA8
#define HEATER_3_PIN                       -1// PB11  // Heater3

#define FAN0_PIN                            -1   // Fan0//PA8   //PB0
#define FAN1_PIN                            PE5   // Fan1
#define FAN2_PIN                            PD12  // Fan2
#define FAN3_PIN                            PD13  // Fan3
#define FAN4_PIN                            PD14  //PA3// PD14  // Fan4
#define FAN5_PIN                            PD15  // Fan5

//
// SD Support
//
#ifndef SDCARD_CONNECTION
  #if HAS_WIRED_LCD
    #define SDCARD_CONNECTION                LCD
  #else
    #define SDCARD_CONNECTION            ONBOARD
  #endif
#endif


#if HAS_TMC_UART


  // Reduce baud rate to improve software serial reliability
  #ifndef TMC_BAUD_RATE
    #define TMC_BAUD_RATE                  19200
  #endif

#endif // HAS_TMC_UART




//
// LCD / Controller
//



//
// NeoPixel LED
//
#ifndef BOARD_NEOPIXEL_PIN
  #define BOARD_NEOPIXEL_PIN                PB10
#endif


