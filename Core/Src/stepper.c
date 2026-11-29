/*
 * stepper.c
 *
 *  Created on: Aug 10, 2025
 *      Author: jaso
 */


#include <stdio.h>
#include <string.h>
#include "stepper.h"
#include "stm32f3xx.h"



void stepperInit(Stepper *s, StepperConfiguration *cfg, float acceleration)
{

    s->config                      = cfg;
    s->currentPosition             = 0;
    s->desiredPosition             = 0;
    s->currentSpeed                = 0.0f;
    s->speedSquared                = 0.0f;
    s->desiredSpeed                = 0;
    s->acceleration2x              = acceleration * 2.0f;
    s->lastPulseTick               = 0;
    s->mode                        = STOPPED;
    s->stopping                    = 0;


    HAL_GPIO_WritePin(s->config->pulsePort, s->config->pulsePin, GPIO_PIN_RESET);

    // Hard-disable this channel’s compare interrupt and clear any stale flags
	TIM_HandleTypeDef *htim = s->config->timerHandle;
	__HAL_TIM_DISABLE_IT(htim, s->config->compareInterruptSource);
	__HAL_TIM_CLEAR_IT(htim,   s->config->compareInterruptSource);
	__HAL_TIM_CLEAR_FLAG(htim, s->config->compareFlag);

	// Park CCR slightly in the past so it can’t immediately match
	uint32_t now = htim->Instance->CNT;
	*s->config->compareRegister = now - 2u;   // recent past; won’t trigger
}

void moveToPosition(Stepper *s, float initialSpeed, int32_t desiredPosition) {

    // check to see if the stepper is stopped
    uint32_t primask_bit = __get_PRIMASK();
    __disable_irq();
    if(s->mode != STOPPED) halt("BUG: moveToPosition() state not STOPPED");
    __set_PRIMASK(primask_bit);


    StepperConfiguration *cfg = s->config;

    printf("moveToPosition desiredPosition:%ld currentPosition:%ld\r\n", desiredPosition, s->currentPosition);

    if(desiredPosition == s->currentPosition) {
        printf("desiredPosition:%ld == currentPosition:%ld -- not moving\r\n", desiredPosition, s->currentPosition);
        return;
    }

	s->mode = POSITION;
	s->stopping = 0;

    s->desiredSpeed = initialSpeed;
    s->desiredPosition = desiredPosition;

    if(s->desiredPosition > s->currentPosition) {
        HAL_GPIO_WritePin(cfg->directionPort, cfg->directionPin, GPIO_PIN_SET);
        s->stepIncrement = 1;
    } else {
        HAL_GPIO_WritePin(cfg->directionPort, cfg->directionPin, GPIO_PIN_RESET);
        s->stepIncrement = -1;
    }

    // Raise immediately; schedule same-channel falling edge
    HAL_GPIO_WritePin(cfg->pulsePort, cfg->pulsePin, GPIO_PIN_SET);

    s->lastPulseTick = cfg->timerHandle->Instance->CNT;
    *cfg->compareRegister = s->lastPulseTick + cfg->pulseWidthTicks;

    __HAL_TIM_ENABLE_IT(cfg->timerHandle, cfg->compareInterruptSource);
}

void stepperStart(Stepper *s, float desiredSpeed, int direction) {

    uint32_t primask_bit = __get_PRIMASK();
    __disable_irq();
    if(s->mode != STOPPED) halt("BUG: stepperStart() state not STOPPED");
    __set_PRIMASK(primask_bit);


    StepperConfiguration *cfg = s->config;

    s->mode = VELOCITY;
    s->stopping = 0;

    s->desiredSpeed = desiredSpeed;

    if(direction == CW) {
        HAL_GPIO_WritePin(s->config->directionPort, s->config->directionPin, GPIO_PIN_SET);
        printf("stating stepper CW\r\n");
        s->stepIncrement = 1;
    } else {
        HAL_GPIO_WritePin(s->config->directionPort, s->config->directionPin, GPIO_PIN_RESET);
        printf("stating stepper CCW\r\n");
        s->stepIncrement = -1;
    }

    // Raise immediately; schedule same-channel falling edge
    HAL_GPIO_WritePin(s->config->pulsePort, s->config->pulsePin, GPIO_PIN_SET);

    s->lastPulseTick = cfg->timerHandle->Instance->CNT;
    *cfg->compareRegister = s->lastPulseTick + cfg->pulseWidthTicks;

    __HAL_TIM_ENABLE_IT(cfg->timerHandle, cfg->compareInterruptSource);
}


void waitUntilStopped(Stepper *s) {
    while(1) {
        uint32_t primask_bit = __get_PRIMASK();
        __disable_irq();
        int m = s->mode;
        __set_PRIMASK(primask_bit);
        if(m == STOPPED) return;
    }
}

void stop(Stepper *s) {
    // no need to disable interrupts, the stopping is volatile
    s->stopping = 1;
}

void changeSpeed(Stepper *s, float newSpeed) {
    uint32_t primask_bit = __get_PRIMASK();
    __disable_irq();
    s->desiredSpeed = newSpeed;
    __DSB();
    __set_PRIMASK(primask_bit);
}

// Move the end point of a POSITION move that is already running.  Only in the
// direction it is already going, and only if there is still room to stop
// there.  Returns 1 if the new end point was taken, 0 if not.
int changeTarget(Stepper *s, int32_t newPosition) {
    int ok = 0;
    uint32_t primask_bit = __get_PRIMASK();
    __disable_irq();
    if (s->mode == POSITION && !s->stopping) {
        int32_t  remaining   = (newPosition - s->currentPosition) * s->stepIncrement;
        uint32_t stepsToStop = (uint32_t)ceilf(s->speedSquared / s->acceleration2x);
        if (remaining > 0 && (uint32_t)remaining > stepsToStop + 2) {
            s->desiredPosition = newPosition;
            ok = 1;
        }
    }
    __DSB();
    __set_PRIMASK(primask_bit);
    return ok;
}

__attribute__((noinline)) int32_t getPosition(Stepper *s) {
    uint32_t primask_bit = __get_PRIMASK();
    __disable_irq();
    __DSB();
    int32_t result = s->currentPosition;
    __set_PRIMASK(primask_bit);
    return result;
}


void printStepperInfo(Stepper *stepper) {
    Stepper s;
    uint32_t primask_bit = __get_PRIMASK();
    __disable_irq();
    memcpy(&s, stepper, sizeof(Stepper));
    __set_PRIMASK(primask_bit);

    StepperConfiguration *cfg = s.config;
    printf("%s:\r\n", cfg->stepperName);

    printf("   lastPulseTick  : %lu\r\n", s.lastPulseTick);
    printf("   currentSpeed   : %ld\r\n", (long)s.currentSpeed);
    printf("   speedSquared   : %ld\r\n", (long)s.speedSquared);
    printf("   desiredSpeed   : %ld\r\n", (long)s.desiredSpeed);
    printf("   acceleration2x : %ld\r\n", (long)s.acceleration2x);

    printf("   mode           : %d\r\n", s.mode);
    printf("   stopping       : %d\r\n", s.stopping);
    printf("   currentPosition: %ld\r\n", s.currentPosition);
    printf("   desiredPosition: %ld\r\n", s.desiredPosition);
    printf("   stepIncrement  : %ld\r\n", s.stepIncrement);
}


void computeNextStepperEvent(Stepper *s) {

    StepperConfiguration *cfg = s->config;

    if (s->mode == POSITION) {
        // we want to get the stepper to a particular step with a velocity of zero
        uint32_t stepsToStop = (uint32_t) ceilf(s->speedSquared / s->acceleration2x);
        int32_t stepsRemaining = s->desiredPosition - s->currentPosition;
        if(stepsRemaining < 0) stepsRemaining = -stepsRemaining;

        // Brake when asked to stop (stop()), or when it's time to brake to
        // land on the target.  Once braking, keep desiredSpeed at 0 even if
        // changeSpeed() is called, so it can't speed up again.
        if (s->stopping || stepsRemaining < stepsToStop) {
            s->desiredSpeed = 0.0f;
            s->stopping = 1;
        }
    } else if (s->mode == VELOCITY && s->stopping) {
        s->desiredSpeed = 0.0f;
    }

    if (s->currentSpeed < s->desiredSpeed) {
        // we need to accelerate to reach the desired speed
        s->speedSquared += s->acceleration2x;
        s->currentSpeed = sqrtf(s->speedSquared);

        if (s->currentSpeed > s->desiredSpeed) {
            s->currentSpeed = s->desiredSpeed;
            s->speedSquared = s->currentSpeed * s->currentSpeed;
        }

    } else if (s->currentSpeed > s->desiredSpeed) {
        // we need to brake to reach the desired speed
        s->speedSquared -= s->acceleration2x;
        if (s->speedSquared <= s->desiredSpeed * s->desiredSpeed) {
            s->currentSpeed = s->desiredSpeed;
            s->speedSquared = s->currentSpeed * s->currentSpeed;
        } else {
            s->currentSpeed = sqrtf(s->speedSquared);
        }
    }

    if (s->currentSpeed == 0.0f) {
        s->speedSquared = 0.0f;
        __HAL_TIM_DISABLE_IT(cfg->timerHandle, cfg->compareInterruptSource);
        s->mode = STOPPED;
        s->stopping = 0;
    } else {
        s->lastPulseTick += (uint32_t) (TIMER_CLOCK_HZ / s->currentSpeed);
        *cfg->compareRegister = s->lastPulseTick;
    }

    __DSB();
}



void stepperHandleIrq(Stepper *s) {
    StepperConfiguration *cfg = s->config;
    TIM_HandleTypeDef *htim = cfg->timerHandle;

    __HAL_TIM_CLEAR_IT(htim, cfg->compareInterruptSource);

    if (cfg->pulsePort->ODR & cfg->pulsePin) {
        // FALL: drive low and schedule a low priority interrupt to compute next pulse
        HAL_GPIO_WritePin(cfg->pulsePort, cfg->pulsePin, GPIO_PIN_RESET);
        s->currentPosition += s->stepIncrement;
        if(s->mode == POSITION && s->currentPosition == s->desiredPosition) {
            __HAL_TIM_DISABLE_IT(cfg->timerHandle, cfg->compareInterruptSource);
            s->mode = STOPPED;
            __DSB();
            return;
        }
        NVIC_SetPendingIRQ(cfg->computeIrqNumber);
    } else {
        // RISE: drive high and schedule the FALL compare
        HAL_GPIO_WritePin(cfg->pulsePort, cfg->pulsePin, GPIO_PIN_SET);
        *cfg->compareRegister = htim->Instance->CNT + cfg->pulseWidthTicks;
    }
    __DSB();
}

