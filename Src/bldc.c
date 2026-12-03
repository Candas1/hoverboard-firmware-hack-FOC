/*
* This file implements FOC motor control.
* This control method offers superior performanace
* compared to previous cummutation method. The new method features:
* ► reduced noise and vibrations
* ► smooth torque output
* ► improved motor efficiency -> lower energy consumption
*
* Copyright (C) 2019-2020 Emanuel FERU <aerdronix@gmail.com>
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

#include "stm32f1xx_hal.h"
#include "defines.h"
#include "setup.h"
#include "config.h"
#include "util.h"
#include "bldc.h"
#include <stdio.h>

extern RT_MODEL *const rtM_Left;
extern RT_MODEL *const rtM_Right;

extern DW   rtDW_Left;                  /* Observable states */
extern ExtU rtU_Left;                   /* External inputs */
extern ExtY rtY_Left;                   /* External outputs */
extern P    rtP_Left;

extern DW   rtDW_Right;                 /* Observable states */
extern ExtU rtU_Right;                  /* External inputs */
extern ExtY rtY_Right;                  /* External outputs */
extern P    rtP_Right;
// ###############################################################################

extern uint8_t ctrlModReq;
static int16_t curDC_max = (I_DC_MAX * A2BIT_CONV);
volatile int pwml = 0;
volatile int pwmr = 0;

extern volatile adc_buf_t adc_buffer;

uint8_t buzzerFreq          = 0;
uint8_t buzzerPattern       = 0;
uint8_t buzzerCount         = 0;
volatile uint32_t buzzerTimer = 0;
static uint8_t  buzzerPrev  = 0;
static uint8_t  buzzerIdx   = 0;
volatile int buzzerState = 0;

uint8_t        enable       = 0;        // initially motors are disabled for SAFETY
static uint8_t enableFin    = 0;

// PWM
uint16_t pwmPeriod;                       // PWM period in timer ticks (2000 at 64 MHz), set by pwmTimingInit()
volatile int16_t pwm_margin;              /* This margin allows to have a window in the PWM signal for proper FOC Phase currents measurement */
uint16_t midpoint;                        // 50 % duty cycle

extern TIM_HandleTypeDef htim_left;
extern TIM_HandleTypeDef htim_right;
extern ADC_HandleTypeDef hadc1;
extern ADC_HandleTypeDef hadc2;
extern ADC_HandleTypeDef hadc3;

// Calibration
motor_t motorL = {
                  .num = 0, 
                  .htim = &htim_left,
                  .hallA_port = LEFT_HALL_U_PORT,
                  .hallB_port = LEFT_HALL_V_PORT,
                  .hallC_port = LEFT_HALL_W_PORT,
                  .hallA_pin = LEFT_HALL_U_PIN,
                  .hallB_pin = LEFT_HALL_V_PIN,
                  .hallC_pin = LEFT_HALL_W_PIN,
                  .ADC1_trigger = ADC1_2_EXTERNALTRIGINJEC_T8_CC4,
                  .ADC2_trigger = ADC1_2_EXTERNALTRIGINJEC_T8_CC4,
                  .ADC3_trigger = ADC3_EXTERNALTRIGINJEC_T8_CC4,
                  .i_phaAB_ch  = ADC_CHANNEL_LEFT_U<<ADC_JSQR_JSQ4_Pos,
                  .i_phaBC_ch  = ADC_CHANNEL_LEFT_V<<ADC_JSQR_JSQ4_Pos,
                  .i_DCLink_ch = ADC_CHANNEL_LEFT_DC<<ADC_JSQR_JSQ4_Pos,
                  .enable = MOTOR_LEFT_ENA,
                  //.rtM = &rtM_Left,
                  .rtY = &rtY_Left, 
                  .rtU = &rtU_Left, 
                  .rtP = &rtP_Left
                  };
motor_t motorR = {
                  .num = 1,
                  .htim = &htim_right,
                  .hallA_port = RIGHT_HALL_U_PORT,
                  .hallB_port = RIGHT_HALL_V_PORT,
                  .hallC_port = RIGHT_HALL_W_PORT,
                  .hallA_pin = RIGHT_HALL_U_PIN,
                  .hallB_pin = RIGHT_HALL_V_PIN,
                  .hallC_pin = RIGHT_HALL_W_PIN,
                  .ADC1_trigger = ADC1_2_3_EXTERNALTRIGINJEC_T1_CC4,
                  .ADC2_trigger = ADC1_2_3_EXTERNALTRIGINJEC_T1_CC4,
                  .ADC3_trigger = ADC1_2_3_EXTERNALTRIGINJEC_T1_CC4,
                  .i_phaAB_ch  = ADC_CHANNEL_RIGHT_U<<ADC_JSQR_JSQ4_Pos,
                  .i_phaBC_ch  = ADC_CHANNEL_RIGHT_V<<ADC_JSQR_JSQ4_Pos,
                  .i_DCLink_ch = ADC_CHANNEL_RIGHT_DC<<ADC_JSQR_JSQ4_Pos,
                  .enable = MOTOR_RIGHT_ENA,
                  //.rtM = &rtM_Right,
                  .rtY = &rtY_Right,
                  .rtU = &rtU_Right,
                  .rtP = &rtP_Right
                  };
volatile uint8_T motorN;
uint8_t phase_balancing = PHASE_BALANCING;

#ifdef ENABLE_ODOMETRY
int16_t odom_l = 0;
int16_t odom_r = 0;

static uint16_t wp_l_prev = 0;
static uint16_t wp_r_prev = 0;

static int16_t hallTickModulo(int16_t m, int16_t n) {
  return (((m % n) + n) % n);
}

static int16_t hallTickDirection(int16_t prev, int16_t curr) {
  static const uint16_t dir_lut[6] = {0, -1, -2, 0, 2, 1};
  return dir_lut[hallTickModulo(prev - curr, 6)];
}
#endif

volatile uint32_t focCount = 0;        // Number of FOC interrupts, checked by the watchdog
volatile uint32_t adcOverrunCount = 0; // Number of conversions that ended while the FOC was still running

void TIM1_UP_IRQHandler(){
  // This runs once per TIM1 cycles because of the repetition counter

  WRITE_REG(TIM1->SR, ~(TIM_SR_UIF));
  // Check the hardware break here: the FOC interrupt stops while a timer is in break
  checkBreak();
  // Run buzzer here as CC4 and ADC interrupts stop when timer output is disabled
  runBuzzer();

  // Regular ADC (battery, button, inputs, temperature): started by the FOC interrupt. Only while that interrupt is
  // stopped (hardware break) it is started here, so that the battery voltage and the button keep being read.
  // Interrupts off: read-modify-write of ADC1->CR2, which the FOC interrupt also changes (switchADC)
  static uint32_t focCountPrev;
  if (focCount == focCountPrev) {
    __disable_irq();
    SET_BIT(ADC1->CR2, (ADC_CR2_SWSTART | ADC_CR2_EXTTRIG));
    __enable_irq();
  }
  focCountPrev = focCount;
}

void ADC1_2_IRQHandler(void){
  uint32_t start = DWT->CYCCNT;
  // No __disable_irq() here: this is the only interrupt at priority 0, nothing can preempt it
  focCount++;
  // Clear the flags first, so that a conversion ending during the FOC calculation can be seen at the end
  __HAL_ADC_CLEAR_FLAG(&hadc1, (ADC_FLAG_JSTRT | ADC_FLAG_JEOC));

  // Reconfigure ADC triggers and channels to sample the alternate motor
  switchADC();

  // Regular ADC started here, right after an injected conversion, every other interrupt (16 kHz): the sequence
  // (about 21 us at 108 MHz, 26 us at 64 MHz) ends before the next injected trigger (31 us later). Started from the
  // TIM1 update, it collided with the left motor measurement (TIM8 half a period apart): the GD32F103 then returned
  // exactly 2048 on both phase currents of the left motor, whenever an injected conversion interrupted the sequence
  static uint8_t regularTurn;
  regularTurn ^= 1;
  if (regularTurn) SET_BIT(ADC1->CR2, (ADC_CR2_SWSTART | ADC_CR2_EXTTRIG));

  // Run FOC calculation and update PWM
  runFOC();

  // The next conversion already ended: the FOC calculation took too long. Its interrupt is already
  // pending in the NVIC, so it runs right after this one, late
  if (READ_BIT(ADC1->SR, ADC_SR_JEOC)) {
    adcOverrunCount++;
  }
  __HAL_ADC_CLEAR_FLAG(&hadc1, (ADC_FLAG_JSTRT | ADC_FLAG_JEOC));

  motor_t *motor = (motorN == 0) ? &motorL : &motorR;
  motor->focCycles = DWT->CYCCNT - start;
  if (motor->focCycles > motor->focCyclesMax) motor->focCyclesMax = motor->focCycles;
}

// Points the injected ADC conversions of one ADC to the other motor, its trigger off (one read-modify-write of CR2)
static void switchADCTo(ADC_TypeDef *adc, uint32_t channels, uint32_t trigger){
  adc->CR2  = (adc->CR2 & ~(ADC_CR2_JEXTTRIG | ADC_CR2_JEXTSEL)) | trigger;
  adc->JSQR = channels;
}

void switchADC(void){
  // The trigger in use tells which motor was just measured
  motorN = (READ_BIT(ADC1->CR2, ADC_CR2_JEXTSEL) == ADC1_2_3_EXTERNALTRIGINJEC_T1_CC4);
  motor_t *next = (motorN == 1) ? &motorL : &motorR;
  if (!next->enable) return;   // Other motor disabled: keep measuring this one

  switchADCTo(ADC1, next->i_phaAB_ch,  next->ADC1_trigger);
  switchADCTo(ADC2, next->i_phaBC_ch,  next->ADC2_trigger);
  switchADCTo(ADC3, next->i_DCLink_ch, next->ADC3_trigger);

  // Triggers on again only once the three ADCs are set (ADC1 also starts ADC2 in dual simultaneous mode)
  SET_BIT(ADC1->CR2, ADC_CR2_JEXTTRIG);
  SET_BIT(ADC2->CR2, ADC_CR2_JEXTTRIG);
  SET_BIT(ADC3->CR2, ADC_CR2_JEXTTRIG);
}

void runFOC(void){
  // No overrun flag: this interrupt is the only one at priority 0 and cannot interrupt itself

  /* Make sure to stop BOTH motors in case of an error */
  enableFin = enable && !rtY_Left.z_errCode && !rtY_Right.z_errCode;

  motor_t *motor = (motorN == 0) ? &motorL : &motorR;
  if (motor->enable) {
    runMotor(motor);
  } else {
    motor->htim->Instance->BDTR &= ~TIM_BDTR_MOE;  // Turn PWM output off if motor disabled
  }
}

void runBuzzer(void){
  // Create square wave for buzzer
  buzzerTimer++;
#ifdef BUZZER_ENABLED
  if (buzzerFreq != 0 && (buzzerTimer / 5000) % (buzzerPattern + 1) == 0) {
    if (buzzerPrev == 0) {
      buzzerPrev = 1;
      if (++buzzerIdx > (buzzerCount + 2)) {    // pause 2 periods
        buzzerIdx = 1;
      }
    }
    if (buzzerTimer % buzzerFreq == 0 && (buzzerIdx <= buzzerCount || buzzerCount == 0)) {
      buzzerState = !buzzerState;
    }
  } else if (buzzerPrev) {
      buzzerState = buzzerPrev = 0;
  }
#endif
  BUZZER_PORT->BSRR = (uint32_t)(buzzerState ? BUZZER_PIN : BUZZER_PIN << 16U);
}

// Converts a number of timer ticks at 64 MHz to the same duration at the real clock (the PWM frequency does not change)
uint16_t pwmTicks(uint16_t ticksAt64MHz){
  return (uint32_t)ticksAt64MHz * pwmPeriod / PWM_PER_64MHZ;
}

// PWM timing from the system clock: call after SystemClock_Config(), before the timers are set up
void pwmTimingInit(void){
  pwmPeriod = SystemCoreClock / 2 / PWM_FREQ;   // Center-aligned: the counter goes up and down in one PWM period
  midpoint  = pwmPeriod / 2;
  motorL.samplingPoint = pwmPeriod - pwmTicks(110);  // Phase currents measured 1.7 us after the top of the counter
  motorR.samplingPoint = pwmPeriod - pwmTicks(110);
}

// Bridge outputs of one timer (channels 1-3, high and low side). Off: both transistors of each phase off (OSSR = 1
// drives them to their inactive level), the wheel turns freely. MOE and channel 4 stay on: channel 4 triggers the
// current measurement, so the FOC interrupt keeps running (it stops when MOE is 0).
#define BRIDGE_OUTPUTS (TIM_CCER_CC1E | TIM_CCER_CC1NE | TIM_CCER_CC2E | TIM_CCER_CC2NE | TIM_CCER_CC3E | TIM_CCER_CC3NE)
void setBridgeOutputs(TIM_TypeDef *tim, uint8_t on){
  if (on) {
    tim->CCER |= BRIDGE_OUTPUTS;
  } else {
    tim->CCER &= ~BRIDGE_OUTPUTS;
  }
}

// Dead time register value (DTG < 128: one step = one timer tick)
uint8_t deadTimeTicks(void){
  return (uint32_t)DEAD_TIME_NS * (SystemCoreClock / 1000000) / 1000;
}

void runMotor(motor_t *motor){
  // ############################### MOTOR CONTROL ###############################

  /* Set motor inputs here */
  motor->rtU->b_motEna     = enableFin && motor->enable;
  motor->rtP->b_diagEna    = motor->test == TEST_DONE ? (DIAG_ENA && motor->enable) : 0; // Diag off during the self tests
  motor->rtU->z_ctrlModReq = ctrlModReq;
  motor->rtU->r_inpTgt     = motor->num == 0 ? pwml : pwmr;
  motor->rtU->b_hallA      = !(motor->hallA_port->IDR & motor->hallA_pin);
  motor->rtU->b_hallB      = !(motor->hallB_port->IDR & motor->hallB_pin);
  motor->rtU->b_hallC      = !(motor->hallC_port->IDR & motor->hallC_pin);
  // rtU_Left.a_mechAngle   = ...; // Angle input in DEGREES [0,360] in fixdt(1,16,4) data type. If `angle` is float use `= (int16_t)floor(angle * 16.0F)` If `angle` is integer use `= (int16_t)(angle << 4)`
  
  // Test 0 is offset calibration, after that offset can be substracted from adc reading
  motor->rtU->i_phaAB      = (int16_t)(motor->test== 0 ? ADC1->JDR1 : motor->calib[0].i_phaAB  - ADC1->JDR1);
  motor->rtU->i_phaBC      = (int16_t)(motor->test== 0 ? ADC2->JDR1 : motor->calib[0].i_phaBC  - ADC2->JDR1);
  motor->rtU->i_DCLink     = (int16_t)(motor->test== 0 ? ADC3->JDR1 : motor->calib[0].i_DCLink - ADC3->JDR1);
  
  if (motor->test > 0){ // After offset calibration only
    // Disable PWM when current limit is reached (current chopping)
    // This is the Level 2 of current protection. The Level 1 should kick in first given by I_MOT_MAX
    if(ABS(motor->rtU->i_DCLink) > curDC_max) {
      motor->htim->Instance->BDTR &= ~TIM_BDTR_MOE;
    }
  }

  // Run calibration/tests (nothing to do once they are over, unless new tests are requested)
  if (motor->state != 7 || motor->selfTestRequest) {
    calibration(motor);
  }
  
  /* Step the controller */
  uint32_t start = DWT->CYCCNT;
  if (motor->num == 0){
    BLDC_controller_step(rtM_Left);
  }else{
    BLDC_controller_step(rtM_Right);
  }
  motor->stepCycles = DWT->CYCCNT - start;
  if (motor->stepCycles > motor->stepCyclesMax) motor->stepCyclesMax = motor->stepCycles;
  
  if (motor->test> 3){
    motor->duty[0] = motor->rtY->DC_phaA;
    motor->duty[1] = motor->rtY->DC_phaB;
    motor->duty[2] = motor->rtY->DC_phaC;
    for(int i=0;i<3;i++){
      // The model output is -1000..1000 for a 2000 tick period (64 MHz): scale it to the real period
      if (pwmPeriod != PWM_PER_64MHZ) {
        motor->duty[i] = (int32_t)motor->duty[i] * pwmPeriod / PWM_PER_64MHZ;
      }
      // Apply midpoint clamp and PWM Margin to allow current measurement for FOC
      motor->duty[i] = (uint16_t)CLAMP(motor->duty[i] + midpoint, pwm_margin, pwmPeriod-pwm_margin);
    }
  }

  // Set motor outputs
  motor->htim->Instance->CCR1  = motor->duty[0];
  motor->htim->Instance->CCR2  = motor->duty[1];
  motor->htim->Instance->CCR3  = motor->duty[2];
  motor->htim->Instance->CCR4  = motor->samplingPoint;

  // Bridge off (wheel free) while the motors are disabled or in error. On during the offset measurement (test 0, all
  // phases at 50 %: with the bridge off the phase current amplifiers drift, 2600-3000+ instead of about 2030 on a
  // GD32F103 at 26 V) and during the requested tests 1-4.
  uint8_t outputsOn = (enableFin && motor->test == TEST_DONE) || IN_RANGE(motor->test, 0, 4);
  if (outputsOn != ((motor->htim->Instance->CCER & BRIDGE_OUTPUTS) != 0)) {
    setBridgeOutputs(motor->htim->Instance, outputsOn);
  }

#ifdef ENABLE_ODOMETRY
  // Hall sensor tick counter (uses this motor's hall table, which the autodetect test can rewrite)
  uint8_t encoding = (uint8_t)((motor->rtU->b_hallA << 2) + (motor->rtU->b_hallB << 1) + motor->rtU->b_hallC);
  int wheel_pos = motor->rtP->vec_hallToPos_Value[encoding];
  if (motor->num == 0) {
    odom_l = hallTickModulo(odom_l + hallTickDirection(wp_l_prev, wheel_pos), 9000);
    wp_l_prev = wheel_pos;
  } else {
    odom_r = hallTickModulo(odom_r - hallTickDirection(wp_r_prev, wheel_pos), 9000);
    wp_r_prev = wheel_pos;
  }
#endif

  // =================================================================
}

// PWM outputs wanted by the enable logic, per timer (AOE bit). Written only by enableMotors(), disableMotors()
// and stopPwmOutputs(). checkBreak() uses it to know which outputs to turn on again after a break.
static uint32_t aoeWantedLeft  = 0;
static uint32_t aoeWantedRight = 0;

// Hardware break state, see checkBreak()
#define BREAK_RELEASE_TICKS  16      // Both break inputs must stay released for 16 calls (1 ms) before the outputs come back
static uint8_t breakPrev = 0;        // bit 0: left break, bit 1: right break, as read at the last call
static uint8_t breakHold = 0;        // Calls left before the outputs come back (0: no break in progress)

void enableMotors(uint8_t silent){
  __disable_irq();                   // BDTR is also changed by checkBreak() and by the FOC interrupt
  if (motorR.enable) aoeWantedRight = TIM_BDTR_AOE;
  if (motorL.enable) aoeWantedLeft  = TIM_BDTR_AOE;
  if (breakHold == 0) {              // During a break, checkBreak() turns the outputs on once it is over
    if (aoeWantedRight) RIGHT_TIM->BDTR |= TIM_BDTR_MOE | TIM_BDTR_AOE;
    if (aoeWantedLeft)  LEFT_TIM->BDTR  |= TIM_BDTR_MOE | TIM_BDTR_AOE;
  }
  __enable_irq();

  if (silent) return;

  // make 2 beeps indicating the motor enable
  beepShort(6); beepShort(4);
  HAL_Delay(100);
  enable = 1; // enable motors
  #if defined(DEBUG_SERIAL_USART2) || defined(DEBUG_SERIAL_USART3) || defined(DEBUG_SEGGER_RTT)
  printf("-- Motors enabled --\r\n");
  #endif
}

// Hardware break (BKIN low: overcurrent on a DC shunt). The timer in break turns its own outputs off (MOE),
// but then the FOC interrupt stops for both motors, and the other bridge would keep its last duty cycle.
// So both bridges are turned off until both break inputs have been released for 1 ms, then the outputs
// wanted by the enable logic come back at the next update event, with a 50 % duty cycle (no voltage)
// until the FOC interrupt runs again.
// Called at 16 kHz from the TIM1 update interrupt, which keeps running during a break. If this interrupt
// stops, a break only turns off its own bridge.
void checkBreak(void){
  // A break is active if its flag is set (catches short pulses) or if BKIN is still low
  // (on GD32F103 the flag can be cleared while BKIN is still low).
  uint8_t left  = (LEFT_TIM->SR  & TIM_SR_BIF) || !(LEFT_TIM_BKIN_PORT->IDR  & LEFT_TIM_BKIN_PIN);
  uint8_t right = (RIGHT_TIM->SR & TIM_SR_BIF) || !(RIGHT_TIM_BKIN_PORT->IDR & RIGHT_TIM_BKIN_PIN);
  uint8_t now   = left | (right << 1);

  if (now) {
    if (left  && !(breakPrev & 1) && motorL.breakCount < UINT16_MAX) motorL.breakCount++;
    if (right && !(breakPrev & 2) && motorR.breakCount < UINT16_MAX) motorR.breakCount++;
    breakHold = BREAK_RELEASE_TICKS;
    __disable_irq();
    LEFT_TIM->BDTR  &= ~(TIM_BDTR_MOE | TIM_BDTR_AOE);
    RIGHT_TIM->BDTR &= ~(TIM_BDTR_MOE | TIM_BDTR_AOE);
    __enable_irq();
    LEFT_TIM->SR  = ~TIM_SR_BIF;     // Write 0 to clear BIF only
    RIGHT_TIM->SR = ~TIM_SR_BIF;
  } else if (breakHold > 0 && --breakHold == 0) {
    // Released for 1 ms: start again from a 50 % duty cycle, not from the duty cycle before the break
    LEFT_TIM->CCR1  = LEFT_TIM->CCR2  = LEFT_TIM->CCR3  = midpoint;
    RIGHT_TIM->CCR1 = RIGHT_TIM->CCR2 = RIGHT_TIM->CCR3 = midpoint;
    __disable_irq();
    LEFT_TIM->BDTR  |= aoeWantedLeft;
    RIGHT_TIM->BDTR |= aoeWantedRight;
    __enable_irq();
  }
  breakPrev = now;
}

// Turn off the PWM outputs of both motors, without relying on the motor state in RAM.
// Used by the fault handlers. AOE is cleared too, so the outputs stay off until the next reset.
void stopPwmOutputs(void){
  aoeWantedLeft = aoeWantedRight = 0;
  LEFT_TIM->BDTR  &= ~(TIM_BDTR_MOE | TIM_BDTR_AOE);
  RIGHT_TIM->BDTR &= ~(TIM_BDTR_MOE | TIM_BDTR_AOE);
  setBridgeOutputs(LEFT_TIM, 0);
  setBridgeOutputs(RIGHT_TIM, 0);
}

void disableMotors(uint8_t silent){
  __disable_irq();                   // BDTR is also changed by checkBreak() and by the FOC interrupt
  if (motorR.enable){
    aoeWantedRight = 0;
    RIGHT_TIM->BDTR &= ~(TIM_BDTR_MOE | TIM_BDTR_AOE);
    setBridgeOutputs(RIGHT_TIM, 0);  // Also off when MOE comes back: the FOC interrupt turns it on, with a new duty cycle
  }
  if (motorL.enable){
    aoeWantedLeft = 0;
    LEFT_TIM->BDTR  &= ~(TIM_BDTR_MOE | TIM_BDTR_AOE);
    setBridgeOutputs(LEFT_TIM, 0);
  }
  __enable_irq();

  if (silent) return;

  // make 2 beeps indicating the motor disable
  beepShort(4); beepShort(6);
  HAL_Delay(100);
  enable = 0; // enable motors
  #if defined(DEBUG_SERIAL_USART2) || defined(DEBUG_SERIAL_USART3) || defined(DEBUG_SEGGER_RTT)
  printf("-- Motors disabled --\r\n");
  #endif
}

// Self-test results, printed from the main loop (blocking UART)
void printCalibration(motor_t *motor){
#if defined(DEBUG_SERIAL_USART2) || defined(DEBUG_SERIAL_USART3) || defined(DEBUG_SEGGER_RTT)
  printf("\r\n %s Motor\r\n",motor->num==0 ? "Left " : "Right ");
  printf("+-------+-----+------+------+-----+-----+\r\n");
  printf("|-------|DCCUR|PHA-AB|PHA-BC|DCCUR|PHASE|\r\n");
  printf("+-------+-----+------+------+-----+-----+\r\n");
  watchdogFeed();   // About 500 characters per table: feed the watchdog (75 ms) on the way
  for(int i=0;i<4;i++){   // Offsets and the 3 phase tests (printed later by the main loop: motor->test may have changed)
    switch (i){
      case 0:
        printf("|Offsets");
        break;
      case 1:
        printf("|Phase A");
        break;
      case 2:
        printf("|Phase B");
        break;
      case 3:
        printf("|Phase C");
        break;
    }
    
    printf("|%05li|%06li|%06li|%s|%s|\r\n",
           motor->calib[i].i_DCLink,
           motor->calib[i].i_phaAB,
           motor->calib[i].i_phaBC,
           motor->calib[i].dccheck    == -1 ? "_____" : motor->calib[i].dccheck    == 1 ? "___OK" : "__NOK",
           motor->calib[i].phasecheck == -1 ? "_____" : motor->calib[i].phasecheck == 1 ? "___OK" : "__NOK"
          );
  }
  if (motor->phaseSwapped) printf("Phase current swapped\r\n");
  printf("\r\n");
  
  watchdogFeed();
  printf("Hall Positions\r\n");
  for(int i = 0;i<8;i++){
    printf("%i,",motor->rtP->vec_hallToPos_Value[i]);
  }
  printf("\r\nHall Angles\r\n");
  for(int i = 0;i<8;i++){
    printf("%i,",motor->vec_hallToAngle_Value[0][i]);
  }  
  printf("\r\n\r\n");

  printf("Hall A  B  C \r\n");
  printf("Min- %i %i %i\r\n",motor->hallA_min,motor->hallB_min,motor->hallC_min);
  printf("Max- %i %i %i\r\n",motor->hallA_max,motor->hallB_max,motor->hallC_max);
  printf("OK?- %i %i %i\r\n",motor->hallA_ok ,motor->hallB_ok ,motor->hallC_ok);
  printf("Table OK? %i%s\r\n", motor->hallTableOk, motor->hallTableOk ? "" : " (previous table kept, not saved)");
  
#endif
}

// Offsets from test 0 compared with the saved ones (in ADC counts, about 48 counts per ampere on the DC current).
// All phases at 50 % during the measurement: a turning wheel is braked (zero voltage vector) and its current disturbs
// the measurement, but then the halls move. A difference without hall movement is a real change (drift, repair): saved.
#define OFFSET_DRIFT     10   // Measured offsets further than this from the saved ones (motor still): save them
static void checkOffsets(motor_t *motor){
  calib_t *c = &motor->calib[0];
  if (motor->hallMoved) {
    if (motor->savedOffsetValid) {                    // The wheel turned during the measurement: use the saved offsets
      c->i_DCLink = motor->savedOffset[0];
      c->i_phaAB  = motor->savedOffset[1];
      c->i_phaBC  = motor->savedOffset[2];
      motor->savedOffsetUsed = 1;
    }
    return;
  }
  int32_t diff = MAX(ABS(c->i_DCLink - motor->savedOffset[0]),
                 MAX(ABS(c->i_phaAB  - motor->savedOffset[1]), ABS(c->i_phaBC - motor->savedOffset[2])));
  if (!motor->savedOffsetValid || diff > OFFSET_DRIFT) {
    motor->offsetSaveRequest = 1;                     // First measurement, or drift (temperature, ageing, repair)
  }
}

void calibration(motor_t *motor){
  #define SAMPLES   1000 // Number of samples for each test. Higher can overflow
  #define WAIT      1000 // Number of cycles to wait
  #define TEST_PWM  80   // PWM value for tests
  #define PHASE_CHECK_THRESHOLD 10 // Value must be higher than this
  #define END_ANGLE 3 * 16 * 360 
  uint8_t pwm = 0;
  uint8_t pos = (motor->rtU->b_hallA<<2) + (motor->rtU->b_hallB<<1) + motor->rtU->b_hallC;

  switch (motor->state){
    case 0:
      // TEST 0 - calibration phase current offset, all pwm's are 0
      motor->test  = 0;
      motor->state = 10; // Next State 
      break;
    case 1:
      // TEST 1 - power only phase U
      motor->test  = 1;
      motor->state = 10; // Next State
      break;
    case 2:
      // TEST 2 - power only phase V
      motor->test  = 2;
      motor->state = 10; // Next State
      break;
    case 3:
      // TEST 3 - power only phase W
      motor->test  = 3;
      motor->state = 10; // Next State
      break;
    case 4:
      // TEST 4 - hall autodetect. Runs in sinusoidal: with an imposed angle the rotor lags it, FOC sees a d-axis current
      // and its d-axis current controller raises the voltage far above TEST_PWM (phase duty cycles 60-85 % apart, DC
      // current 4-8 A measured on a GD32F103 at 26 V; the rotor no longer follows and the hall table comes out wrong)
      motor->test  = 4;
      motor->rtU->b_motEna = motor->rtP->b_angleMeasEna = 1;
      motor->rtU->z_ctrlModReq = VLT_MODE;
      motor->rtU->r_inpTgt = TEST_PWM;
           
      switch (motor->substate){
        case 0:
          motor->ctrlTypSaved = motor->rtP->z_ctrlTypSel;
          motor->rtP->z_ctrlTypSel = SIN_CTRL;
          for (int i = 0; i < 8; i++) motor->hallTableOld[i] = motor->rtP->vec_hallToPos_Value[i];
          motor->autodetect_dir = 1;
          // Reinit HalltoAngle table
          for(int i = 0;i<8;i++) motor->vec_hallToAngle_Value[0][i] = motor->vec_hallToAngle_Value[1][i] = 0;

          motor->hallA_min = motor->hallB_min = motor->hallC_min = 1;
          motor->hallA_max = motor->hallB_max = motor->hallC_max = 0;

          motor->calib[motor->test].count = 0; // Reset counter for next substate
          motor->substate++;
          break;
        case 1:
          // Use angle input as a workaround to run in the motor in open mode, being able to target a particular electric angle
          motor->rtU->a_mechAngle = 0;
          motor->rtU->r_inpTgt = MAP(motor->calib[motor->test].count,0,WAIT,0,TEST_PWM);
          // Wait for motor to align
          if (motor->calib[motor->test].count++ == WAIT ) motor->substate++;
          break;
        case 2:
          if (( motor->autodetect_dir == 1 && (motor->rtU->a_mechAngle < END_ANGLE / motor->rtP->n_polePairs))||
              ( motor->autodetect_dir == -1 && (motor->rtU->a_mechAngle > 0))){
            
            // Wait for motor to align to this angle
            if (motor->calib[motor->test].count++ % 100 == 0){
              // Electrical angle without wraping around 360-0
              motor->a_elecAngle = (motor->rtU->a_mechAngle * motor->rtP->n_polePairs / 16);
              
              // Accumulate angle and increment count for hall position
              motor->vec_hallToAngle_Value[0][pos] += motor->a_elecAngle;
              motor->vec_hallToAngle_Value[1][pos]++;
            
              // Increment mechanical angle
              motor->rtU->a_mechAngle+= motor->autodetect_dir;
             
              // Save min/max state for hall
              motor->hallA_min = MIN(motor->hallA_min,motor->rtU->b_hallA);
              motor->hallB_min = MIN(motor->hallB_min,motor->rtU->b_hallB);
              motor->hallC_min = MIN(motor->hallC_min,motor->rtU->b_hallC);
              motor->hallA_max = MAX(motor->hallA_max,motor->rtU->b_hallA);
              motor->hallB_max = MAX(motor->hallB_max,motor->rtU->b_hallB);
              motor->hallC_max = MAX(motor->hallC_max,motor->rtU->b_hallC);            
            }
            
            //if ( motor->autodetect_dir == 1) motor->rtP->vec_hallToPos_Value[pos] = (motor->rtY->a_elecAngle+60)/60 % 6;
          }else{
            if (motor->autodetect_dir == 1){
              // Change direction
              motor->autodetect_dir = -1;
            }else{
              // End
              motor->substate++;
            }
          }
          break;
        case 3:
          // Calculate Average Angle for each hall position
          for(int i = 0;i<8;i++){
            if (motor->vec_hallToAngle_Value[1][i] != 0){
              motor->vec_hallToAngle_Value[0][i] = (motor->vec_hallToAngle_Value[0][i] / motor->vec_hallToAngle_Value[1][i]) % 360;
              motor->rtP->vec_hallToPos_Value[i] = ( ( motor->vec_hallToAngle_Value[0][i] + 60) / 60 ) % 6;
            }
          }

          // Valid table: hall states 1 to 6 give the positions 0 to 5, each once. Else the rotor did not follow
          // (supply current limit, wheel blocked): the previous table is put back and nothing is saved
          {
            uint8_t seen = 0;
            for (int i = 1; i <= 6; i++) seen |= 1 << motor->rtP->vec_hallToPos_Value[i];
            motor->hallTableOk = (seen == 0x3F);
            if (!motor->hallTableOk) {
              for (int i = 0; i < 8; i++) motor->rtP->vec_hallToPos_Value[i] = motor->hallTableOld[i];
            }
          }
        
          // Check if hall state changed
          motor->hallA_ok = motor->hallA_min != motor->hallA_max; 
          motor->hallB_ok = motor->hallB_min != motor->hallB_max;
          motor->hallC_ok = motor->hallC_min != motor->hallC_max;

          motor->calib[motor->test].count = 0;
          motor->substate++;
          break;
        case 4:
          motor->rtU->r_inpTgt = MAP(motor->calib[motor->test].count,0,WAIT,TEST_PWM,0);
          
          if (motor->calib[motor->test].count++ == WAIT ) {
            motor->rtP->b_angleMeasEna = 0;
            motor->rtP->z_ctrlTypSel = motor->ctrlTypSaved;
            motor->substate = 0;
            motor->state++;
          }
          break;
      }
      break;
    case 5:
      // Print results
      motor->printResults = 1; // Printed by the main loop: printf() blocks, it must not run in this interrupt
      motor->state++; // Next State
      break;
    case 6:
      // Process errors
      if (motor->hallA_max + motor->hallB_max + motor->hallC_max == 0){
        // all halls are always low, cable not plugged ? missing 5v or GND ?
        motor->rtY->z_errCode = 3;
      }else if ( motor->hallA_max + motor->hallB_max + motor->hallC_max < 3 ){
        // at least one hall is always low, it's defective
        motor->rtY->z_errCode = 1;
      }else if ( motor->hallA_min + motor->hallB_min + motor->hallC_min > 0 ){
        // at least one hall is always high, it's shorted
        motor->rtY->z_errCode = 2;
      }

      motor->test = TEST_DONE;
      motor->selfTestDone = 1;  // Results saved to flash by the main loop
      motor->state++; // Next State
      break;
    case 7:
      // End. Tests 1-4 run again only on request (button gesture or $TEST command, see selfTestStart())
      if (motor->selfTestRequest) {
        motor->selfTestRequest = 0;
        motor->duty[0] = motor->duty[1] = motor->duty[2] = 0;  // Not the last duty cycles of the model during the first test states
        motor->state = 1;
      }
      break;
    case 10:
      // Initialize counter
      motor->calib[motor->test].count = 0;
      motor->hallStart = pos;
      motor->hallMoved = 0;
      motor->state++; // Next State
      break;
    case 11:
      // Increase pwm until reaching TEST_PWM for each Phase depending on test number
      // Test 0 (offsets): all phases at 50 %, no voltage across the motor, the low side shunts see no current
      pwm = MAP(motor->calib[motor->test].count,0, WAIT, 0, TEST_PWM);
      motor->duty[0] = (motor->test == 0) ? midpoint : (motor->test == 1) ? pwmTicks(pwm) : 0;
      motor->duty[1] = (motor->test == 0) ? midpoint : (motor->test == 2) ? pwmTicks(pwm) : 0;
      motor->duty[2] = (motor->test == 0) ? midpoint : (motor->test == 3) ? pwmTicks(pwm) : 0;
      if (motor->calib[motor->test].count++ == WAIT - 1) motor->state++;
      break;  
    case 12:
      // Initialize variables
      motor->calib[motor->test].count      = 0;
      motor->calib[motor->test].i_phaAB    = 0;
      motor->calib[motor->test].i_phaBC    = 0;
      motor->calib[motor->test].i_DCLink   = 0;
      motor->calib[motor->test].dccheck    = -1;
      motor->calib[motor->test].phasecheck = -1;
      motor->state++;
      break;
    case 13:
      // Integrate ADC values
      if (pos != motor->hallStart) motor->hallMoved = 1;   // The wheel turns: the offsets may be wrong (test 0)
      motor->calib[motor->test].i_phaAB  += motor->rtU->i_phaAB;
      motor->calib[motor->test].i_phaBC  += motor->rtU->i_phaBC;
      motor->calib[motor->test].i_DCLink += motor->rtU->i_DCLink;
      if (motor->calib[motor->test].count++ == SAMPLES-1) motor->state++;
      break; 
    case 14:
      // Calculate average
      motor->calib[motor->test].i_phaAB  /= SAMPLES;
      motor->calib[motor->test].i_phaBC  /= SAMPLES;
      motor->calib[motor->test].i_DCLink /= SAMPLES;
      
      if (IN_RANGE(motor->test,1,3)){
        motor->calib[motor->test].dccheck = (motor->calib[motor->test].i_DCLink < 0);
        
        if (motor->num == 0 && motor->test == 1 ) motor->calib[motor->test].phasecheck = (motor->calib[motor->test].i_phaAB > PHASE_CHECK_THRESHOLD);
        if (motor->num == 0 && motor->test == 2 ) motor->calib[motor->test].phasecheck = (motor->calib[motor->test].i_phaBC > PHASE_CHECK_THRESHOLD);
        if (motor->num == 1 && motor->test == 2 ) motor->calib[motor->test].phasecheck = (motor->calib[motor->test].i_phaAB > PHASE_CHECK_THRESHOLD);
        if (motor->num == 1 && motor->test == 3 ) motor->calib[motor->test].phasecheck = (motor->calib[motor->test].i_phaBC > PHASE_CHECK_THRESHOLD);
      }

      if (motor->test == 3 &&
         (( motor->num == 0 && 
           motor->calib[1].phasecheck == 0 && 
           motor->calib[2].phasecheck == 0 && 
           motor->calib[1].i_phaBC > PHASE_CHECK_THRESHOLD &&
           motor->calib[2].i_phaAB > PHASE_CHECK_THRESHOLD) || 
         ( motor->num == 1 && 
           motor->calib[2].phasecheck == 0 && 
           motor->calib[3].phasecheck == 0 && 
           motor->calib[2].i_phaBC > PHASE_CHECK_THRESHOLD &&
           motor->calib[3].i_phaAB > PHASE_CHECK_THRESHOLD))) {
        // Phase current are swapped
        uint32_t tmp_ch,i_phaTMP;
        // Swap ADC channels
        tmp_ch = motor->i_phaAB_ch;
        motor->i_phaAB_ch = motor->i_phaBC_ch;
        motor->i_phaBC_ch = tmp_ch;
        // Swap Offsets
        i_phaTMP = motor->calib[0].i_phaAB;
        motor->calib[0].i_phaAB = motor->calib[0].i_phaBC;
        motor->calib[0].i_phaBC = i_phaTMP;

        motor->phaseSwapped = !motor->phaseSwapped;   // The channels may already be swapped by the saved self-test results
        motor->test = 1; // Redo the test to clear the checks  
      }else{
        if (motor->test == 0){
          // Only the offsets at start-up: the other tests run on request (wheels lifted), their results are saved to flash
          checkOffsets(motor);
          motor->test = TEST_DONE;
        }else{
          // Autodetect
          motor->test++;
        }
      }
      motor->state = motor->test;

      break;
    default:
       break;
  }     
}

