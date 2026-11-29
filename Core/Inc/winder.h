/*
 * winder.h
 *
 *  Created on: Jul 10, 2025
 *      Author: jaso
 */

#ifndef INC_WINDER_H_
#define INC_WINDER_H_

#include <stdint.h>
#include "machine.h"

// the clock is running at 36 Mhz
#define TICKS_PER_SEC 36000000

// stepper acceleration steps/second^2
#define ACCELERATION 300000


// how wide is the pulse (20 microseconds)
#define PULSE_WIDTH_TICKS 720

// if an event will happen with 100 microseconds then just wait to fire the event.
#define TOO_CLOSE_TO_EVENT 3600

// A button change is accepted only after the new level has been seen
// continuously (at least two polls) for DEBOUNCE_MS.
#define DEBOUNCE_MS 30

#define RED    1
#define YELLOW 2
#define GREEN  3

typedef struct {
    uint32_t time;          // HAL_GetTick() when the raw level first differed
    int count;              // accepted presses
    int last;               // count already reported by newPress()
    uint8_t  pressed;       // debounced state
    uint8_t  changing;      // raw level differs from 'pressed' since 'time'

} Button;

typedef struct {
    Button left;
    Button right;
    Button center;
    Button top;
    Button bottom;
} ButtonState;

void initializeButtonState(ButtonState *bs);
void updateButtonState(ButtonState *bs);
int newPress(Button *b);

void setLight(int color);

int isLeft();
int isRight();
int isTop();
int isBottom();
int isCenter();

// carriage homing (winder.c)
extern int carriageLocationKnown;
void homeCarriage(void);

int main_menu(char* date, char* time);

#endif /* INC_WINDER_H_ */
