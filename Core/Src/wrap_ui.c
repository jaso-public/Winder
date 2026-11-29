/*
 * wrap_ui.c
 *
 * Operator interface for wrap(): light tower, LCD screens, buttons and the
 * settings editor.  See wrap_ui.h for what the lights mean.
 */

#include <stdio.h>
#include <string.h>

#include "main.h"
#include "lcd.h"
#include "winder.h"
#include "wrap_ui.h"

extern ButtonState bs;

#define LCD_COLS        20
#define FLASH_PERIOD_MS 250


// ---------------------------------------------------------------------------
// Light tower
// ---------------------------------------------------------------------------

static LightMode lightMode = LIGHT_SETUP;
static uint32_t  lightToggledAt;
static int       lightOn;

static int lightColor(LightMode m) {
    switch (m) {
    case LIGHT_SETUP:
    case LIGHT_WAITING: return YELLOW;
    case LIGHT_WINDING:
    case LIGHT_DONE:    return GREEN;
    case LIGHT_FAULT:   return RED;
    }
    return RED;
}

static int lightFlashes(LightMode m) {
    return m == LIGHT_WAITING || m == LIGHT_DONE || m == LIGHT_FAULT;
}

static void lightApply(void) {
    setLight(lightOn ? lightColor(lightMode) : 0);     // 0 = all off
}

void lightsSet(LightMode mode) {
    lightMode      = mode;
    lightOn        = 1;
    lightToggledAt = HAL_GetTick();
    lightApply();
}

void lightsService(void) {
    if (!lightFlashes(lightMode)) return;
    uint32_t now = HAL_GetTick();
    if (now - lightToggledAt < FLASH_PERIOD_MS) return;
    lightToggledAt = now;
    lightOn = !lightOn;
    lightApply();
}


// ---------------------------------------------------------------------------
// LCD helpers
// ---------------------------------------------------------------------------

void fmtFixed(char *buf, int size, float v, int decimals) {
    int32_t scale = 1;
    for (int i = 0; i < decimals; i++) scale *= 10;
    int neg = v < 0.0f;
    if (neg) v = -v;
    int32_t x = (int32_t)(v * scale + 0.5f);
    if (decimals == 0)
        snprintf(buf, size, "%s%ld", neg ? "-" : "", (long)x);
    else
        snprintf(buf, size, "%s%ld.%0*ld", neg ? "-" : "", (long)(x / scale), decimals, (long)(x % scale));
}

void uiLine(int row, const char *text) {
    char line[LCD_COLS + 1];
    snprintf(line, sizeof(line), "%-20.20s", text ? text : "");
    lcd_set_cursor(0, row);
    lcd_write_string(line);
}

void uiMessage(const char *l0, const char *l1, const char *l2, const char *l3) {
    uiLine(0, l0);
    uiLine(1, l1);
    uiLine(2, l2);
    uiLine(3, l3);
    printf("[wrap] %s | %s | %s | %s\r\n", l0 ? l0 : "", l1 ? l1 : "", l2 ? l2 : "", l3 ? l3 : "");
}

// ---------------------------------------------------------------------------
// Debounced button helpers. Everything here uses bs.*.pressed (debounced),
// never the raw isLeft()/isRight() pins.
// ---------------------------------------------------------------------------

static void forgetPresses(void) {
    (void)newPress(&bs.left);  (void)newPress(&bs.right); (void)newPress(&bs.center);
    (void)newPress(&bs.top);   (void)newPress(&bs.bottom);
}

// Wait until every button is (debounced) released, then drop pending
// presses, so a press from the previous screen can't leak into this one.
static void waitAllReleased(void) {
    do {
        updateButtonState(&bs);
        lightsService();
    } while (bs.left.pressed || bs.right.pressed || bs.center.pressed ||
             bs.top.pressed  || bs.bottom.pressed);
    forgetPresses();
}

static int cancelHeld(void) {
    if (bs.left.pressed && bs.right.pressed) {
        waitAllReleased();
        return 1;
    }
    return 0;
}

// Left/Right stepping: one step per press; after 400 ms held, repeat every
// 80 ms. Repeat continues only while the same button stays held.
typedef struct { int dir; uint32_t at; } Repeat;

static int leftRightStep(Repeat *r) {
    uint32_t now = HAL_GetTick();
    int pr = newPress(&bs.right), pl = newPress(&bs.left);
    if (pr && !pl) { r->dir = +1; r->at = now + 400; return +1; }
    if (pl && !pr) { r->dir = -1; r->at = now + 400; return -1; }

    Button *held = r->dir > 0 ? &bs.right : &bs.left;
    Button *other = r->dir > 0 ? &bs.left : &bs.right;
    if (r->dir == 0 || !held->pressed || other->pressed) { r->dir = 0; return 0; }
    if ((int32_t)(now - r->at) < 0) return 0;
    r->at = now + 80;
    return r->dir;
}

int uiWaitForCenter(void) {
    waitAllReleased();                          // ignore a press made before we got here
    while (1) {
        updateButtonState(&bs);
        lightsService();
        if (cancelHeld()) return 0;
        if (newPress(&bs.center)) return 1;
    }
}


// ---------------------------------------------------------------------------
// Settings editor:  Top/Bottom = choose,  Left/Right = -/+ (hold to repeat),
//                   C = start,  Left+Right = cancel
// ---------------------------------------------------------------------------

typedef struct {
    const char *label;
    float      *f;          // either a float ...
    int        *i;          // ... or an int setting
    float       step, lo, hi;
    int         decimals;
} EditItem;

static void itemValue(const EditItem *it, char *buf, int size) {
    if (it->f) fmtFixed(buf, size, *it->f, it->decimals);
    else       snprintf(buf, size, "%d", *it->i);
}

static void itemAdjust(const EditItem *it, int dir) {
    if (it->f) {
        float v = *it->f + dir * it->step;
        *it->f = v < it->lo ? it->lo : (v > it->hi ? it->hi : v);
    } else {
        int v = *it->i + dir * (int)it->step;
        *it->i = v < (int)it->lo ? (int)it->lo : (v > (int)it->hi ? (int)it->hi : v);
    }
}

static void editorDraw(const EditItem *items, int count, int current, int top) {
    uiLine(0, "Setup C=go  L+R=quit");
    for (int row = 0; row < 3; row++) {
        int k = top + row;
        char line[48], val[12];          // uiLine() trims to 20
        if (k >= count) { uiLine(row + 1, ""); continue; }
        itemValue(&items[k], val, sizeof(val));
        snprintf(line, sizeof(line), "%c%-11.11s%8s", k == current ? '>' : ' ', items[k].label, val);
        uiLine(row + 1, line);
    }
}

int uiEditConfig(WrapConfig *cfg) {
    WrapConfig w = *cfg;                         // edit a copy; keep it only on C
    const EditItem items[] = {
        { "Right end",   &w.rightEndIn,     0, 0.125f, 0.0f,  CARRIAGE_MAX_TRAVEL_IN, 3 },
        { "Max length",  &w.maxLengthIn,    0, 0.250f, 2.0f,  WRAP_MAX_LENGTH_IN, 2 },
        { "Unwind at",   &w.unwindPosIn,    0, 0.250f, 0.0f,  CARRIAGE_MAX_TRAVEL_IN, 2 },
        { "Valley dia",  &w.mandrelDiaIn,   0, 0.010f, 0.5f,  12.0f, 3 },
        { "Step min",    &w.stepMinIn,      0, 0.010f, 0.02f, 1.0f,  2 },
        { "Tow width",   &w.towWidthIn,     0, 0.005f, 0.02f, 1.0f,  3 },
        { "Tow thick",   &w.towThicknessIn, 0, 0.001f, 0.001f,0.1f,  3 },
        { "Passes/lyr",  0, &w.circuits,       1,      1,     WRAP_MAX_CIRCUITS, 0 },
        { "Barrel rps",  &w.barrelRps,      0, 0.05f,  0.05f, 3.0f,  2 },
        { "Full finish", 0, &w.fullFinish,     1,      0,     1,     0 },
    };
    const int count = sizeof(items) / sizeof(items[0]);
    int current = 0, top = 0;
    Repeat rep = { 0, 0 };

    waitAllReleased();
    editorDraw(items, count, current, top);

    while (1) {
        updateButtonState(&bs);
        lightsService();

        if (cancelHeld()) return 0;
        if (newPress(&bs.center)) {
            *cfg = w;
            return 1;
        }

        int moved = 0;
        if (newPress(&bs.top)    && current > 0)         { current--; moved = 1; }
        if (newPress(&bs.bottom) && current < count - 1) { current++; moved = 1; }
        if (current < top)      top = current;
        if (current > top + 2)  top = current - 2;

        int dir = leftRightStep(&rep);
        if (dir) { itemAdjust(&items[current], dir); moved = 1; }

        if (moved) editorDraw(items, count, current, top);
    }
}


// ---------------------------------------------------------------------------
// Progress and result screens
// ---------------------------------------------------------------------------

static int totalLayers;
void uiSetTotalLayers(int total) { totalLayers = total; }

void uiShowCircuit(int layer, int circuit, int circuits) {
    char line[48];
    if (totalLayers > 0)
        snprintf(line, sizeof(line), "Lyr %d/%d pass %d/%d", layer, totalLayers, circuit + 1, circuits);
    else
        snprintf(line, sizeof(line), "Layer %d  pass %d/%d", layer, circuit + 1, circuits);
    uiLine(0, line);
}

void uiShowBarrel(float lengthIn, float diaIn) {
    char line[48], v[12];
    fmtFixed(v, sizeof(v), lengthIn, 2);
    snprintf(line, sizeof(line), "Barrel %s in", v);
    uiLine(1, line);
    fmtFixed(v, sizeof(v), diaIn, 3);
    snprintf(line, sizeof(line), "Est dia %s", v);
    uiLine(2, line);
    uiLine(3, "L+R = stop");
}

int uiAskNumber(const char *title, float *value, float step, float lo, float hi, int decimals) {
    float    v = *value;
    Repeat   rep = { 0, 0 };
    int      redraw = 1;
    char     num[12], line[48];

    waitAllReleased();                  // the C that accepted the last screen
    uiMessage(title, NULL, "L/R = -/+  C = OK", "L+R = cancel");

    while (1) {
        if (redraw) {
            fmtFixed(num, sizeof(num), v, decimals);
            snprintf(line, sizeof(line), "      %s", num);
            uiLine(1, line);
            redraw = 0;
        }
        updateButtonState(&bs);
        lightsService();
        if (cancelHeld()) return 0;
        if (newPress(&bs.center)) { *value = v; return 1; }

        int dir = leftRightStep(&rep);
        if (dir) {
            v += dir * step;
            if (v < lo) v = lo;
            if (v > hi) v = hi;
            redraw = 1;
        }
    }
}

void uiShowLayer(int layer, const WrapModel *m, const LayerPlan *p) {
    char line[48], a[12], b[12];     // uiLine() trims to 20

    uiShowCircuit(layer, 0, p->circuits);

    if (p->kind == LAYER_MEASURE) {
        uiLine(1, "Measuring profile");
        uiLine(2, "Finding shoulders");
        uiLine(3, "");
        return;
    } else if (p->kind == LAYER_FULL) {
        snprintf(line, sizeof(line), "Full length, %d left", p->layersLeft);
        uiLine(1, line);
    } else {
        fmtFixed(a, sizeof(a), p->firstCell * m->cellIn, 2);
        fmtFixed(b, sizeof(b), p->endCell * m->cellIn, 2);
        snprintf(line, sizeof(line), "Fill %s-%s in", a, b);
        uiLine(1, line);
    }

    fmtFixed(a, sizeof(a), m->est[m->regionFirst], 3);
    fmtFixed(b, sizeof(b), m->target[m->regionFirst], 3);
    snprintf(line, sizeof(line), "Right %s>%s", a, b);
    uiLine(2, line);

    fmtFixed(a, sizeof(a), m->est[m->regionEnd - 1], 3);
    fmtFixed(b, sizeof(b), m->target[m->regionEnd - 1], 3);
    snprintf(line, sizeof(line), "Left  %s>%s", a, b);
    uiLine(3, line);
}

// Wait for C (returns 0) or Right (returns 1).
static int waitForCenterOrRight(void) {
    waitAllReleased();          // e.g. the L+R that stopped the wrap
    while (1) {
        updateButtonState(&bs);
        lightsService();
        if (newPress(&bs.center)) return 0;
        if (newPress(&bs.right))  return 1;
    }
}

int uiShowResult(WrapStatus s, int layer, const char *detail, int canUnwind) {
    char lay[48];                                // uiLine() trims to 20
    const char *last = canUnwind ? "C=menu  R=unwind" : "C = menu";
    snprintf(lay, sizeof(lay), "at layer %d", layer);

    switch (s) {
    case WRAP_COMPLETE:
        lightsSet(LIGHT_DONE);
        snprintf(lay, sizeof(lay), "%d layers wound", layer);
        uiMessage("WRAP COMPLETE", lay, "Cut fiber, remove", "C = menu");
        break;
    case WRAP_ABORTED:
        lightsSet(LIGHT_WAITING);
        uiMessage("Wrap stopped", "by operator", lay, last);
        break;
    case WRAP_FIBER_OUT:
        lightsSet(LIGHT_FAULT);
        uiMessage("FIBER OUT / BROKEN", lay, detail, last);
        break;
    case WRAP_LIMIT_SWITCH:
        lightsSet(LIGHT_FAULT);
        uiMessage("LIMIT SWITCH TRIPPED", lay, "Re-home carriage", last);
        break;
    case WRAP_NOT_HOMED:
        lightsSet(LIGHT_FAULT);
        uiMessage("Carriage not homed", "Home it first", NULL, last);
        break;
    case WRAP_CONFIG_ERROR:
        lightsSet(LIGHT_FAULT);
        uiMessage("Settings problem:", detail, NULL, last);
        break;
    default:
        return 0;
    }
    if (s == WRAP_COMPLETE || !canUnwind) {
        uiWaitForCenter();
        return 0;
    }
    return waitForCenterOrRight();
}
