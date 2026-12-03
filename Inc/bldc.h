/*
* This file is part of the hoverboard-firmware-hack project.
*
* Copyright (C) 2017-2018 Rene Hopf <renehopf@mac.com>
* Copyright (C) 2017-2018 Nico Stute <crinq@crinq.de>
* Copyright (C) 2017-2018 Niklas Fauth <niklas.fauth@kit.fail>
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
* along with this program.  If not, see <http://www.gnu.org/licenses/>.
*/

// Define to prevent recursive inclusion
#ifndef BLDC_H
#define BLDC_H

// Matlab includes and defines - from auto-code generation
// ###############################################################################
#include "BLDC_controller.h"           /* Model's header file */
#include "rtwtypes.h"

typedef struct
{
  uint16_t count;
  int32_t  i_DCLink;
  int32_t  i_phaAB;
  int32_t  i_phaBC;
  int8_t   dccheck;
  int8_t   phasecheck;
}calib_t;

#define TEST_DONE 7   // motor_t.test once the self tests are over: the model drives the PWM, diagnostics on

typedef struct
{
  uint8_t num;
  // Autodetect
  calib_t calib[5];
  uint8_t test;
  uint8_t state;
  uint8_t substate;
  volatile uint8_t printResults; // Self-test results ready: set by the FOC interrupt, printed and cleared by the main loop
  volatile uint8_t selfTestRequest; // Tests 1-4 requested: set by selfTestStart() (main loop), cleared by the FOC interrupt when they start
  volatile uint8_t selfTestDone;    // Tests 1-4 over: set by the FOC interrupt, cleared by selfTestSave() (main loop)
  // Phase current offsets saved in flash, used when the start-up measurement is doubtful (wheel turning at a reset)
  int32_t savedOffset[3];            // i_DCLink, i_phaAB, i_phaBC, in the current ADC channel order
  uint8_t savedOffsetValid;
  uint8_t savedOffsetUsed;           // The saved offsets replaced the measured ones at start-up
  uint8_t hallStart;                 // Hall position at the start of the offset measurement
  uint8_t hallMoved;                 // The hall position changed during the offset measurement
  volatile uint8_t offsetSaveRequest; // Set by the FOC interrupt, cleared by offsetsSave() (main, before the loop)
  int8_t autodetect_dir;
  int16_t a_elecAngle;
  int32_T vec_hallToAngle_Value[2][8];
  uint8_t hallA_min;
  uint8_t hallB_min;
  uint8_t hallC_min;
  uint8_t hallA_max;
  uint8_t hallB_max;
  uint8_t hallC_max;
  uint8_t hallA_ok;
  uint8_t hallB_ok;
  uint8_t hallC_ok;
  uint8_t hallTableOk;     // Autodetected table valid: hall states 1-6 give the positions 0-5, each once
  int8_t  hallTableOld[8]; // Table before the autodetect, put back if the new one is not valid
  uint8_t ctrlTypSaved;   // Control type before the hall autodetect (test 4 runs in sinusoidal)
  uint8_t enable;
  uint16_t breakCount;    // Number of hardware break events (BKIN low: overcurrent)
  // Execution time in CPU cycles (DWT counter), read by SWD
  uint32_t focCycles;     // Last FOC interrupt for this motor
  uint32_t focCyclesMax;  // Longest FOC interrupt for this motor since boot
  uint32_t stepCycles;    // Last BLDC_controller_step()
  uint32_t stepCyclesMax; // Longest BLDC_controller_step() since boot
  // Timer/PWM
  TIM_HandleTypeDef *htim;
  int16_t duty[3];
  // Hall
  GPIO_TypeDef *hallA_port;      // Each hall has its own port: they do not have to be on the same port
  GPIO_TypeDef *hallB_port;
  GPIO_TypeDef *hallC_port;
  uint16_t hallA_pin;
  uint16_t hallB_pin;
  uint16_t hallC_pin;
  // Current sensing
  uint32_t ADC1_trigger;
  uint32_t ADC2_trigger;
  uint32_t ADC3_trigger;
  uint32_t i_phaAB_ch;
  uint32_t i_phaBC_ch;
  uint8_t phaseSwapped;
  uint32_t i_DCLink_ch;
  uint16_t samplingPoint;
  // Model
  RT_MODEL *const rtM;
  ExtU *rtU;
  ExtY *rtY;
  P *rtP;
}motor_t;

void TIM1_Update(void);
extern uint16_t pwmPeriod;
extern motor_t motorL;
extern motor_t motorR;
uint16_t pwmTicks(uint16_t ticksAt64MHz);
void pwmTimingInit(void);
void setBridgeOutputs(TIM_TypeDef *tim, uint8_t on);
uint8_t deadTimeTicks(void);
void switchADC(void);
void calibration(motor_t *motor);
void printCalibration(motor_t *motor);
void runFOC(void);
void runBuzzer(void);
void runMotor(motor_t *motor);
void motorLeft(void);
void motorRight(void);
void enableMotors(uint8_t silent);
void disableMotors(uint8_t silent);
void stopPwmOutputs(void);
void checkBreak(void);

#endif

