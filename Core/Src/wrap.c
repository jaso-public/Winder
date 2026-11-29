/*
 * wrap.c
 *
 * wrap(): wind carbon tow onto the barrel, layer by layer, until the outside
 * fills the valley between the barrel's two shoulders to a cone that runs from
 * the right shoulder's diameter to the left shoulder's (both are measured).
 *
 * Call tree
 * ---------
 *   wrap()
 *     prepare()                 homed?  settings  first plan  move to the right end  operator starts
 *     windAllLayers()           barrel runs continuously from here until the end
 *       windLayer()             one layer = `circuits` out-and-back passes on a fixed rhythm
 *         dwellUntil()          wait at an end (>= dwellRevs turns), measure the hoop wraps
 *         runPass()             traverse cell by cell: speed per cell, sample, check fiber
 *       modelUpdate()           (wrap_model.c) diameter estimate, once per layer
 *       modelPlanLayer()        (wrap_model.c) where and how fast the next layer goes
 *     stopAll() / uiShowResult()
 *     unwindBarrel()            after a fault, if chosen: barrel back to where it started
 *
 *   wrapBarrel()                plain version: no measuring, operator gives length + layers
 *     askBarrelJob()            length (16" start, 0.25" steps), layers (30 start)
 *     windBarrelLayers()        full-length layers; diameter estimate only sets speeds
 *
 * Timing rules
 * ------------
 *  - While the carriage is moving (runPass) only integer bookkeeping is done:
 *    no printf, no LCD, no float maths beyond one compare per cell.
 *  - LCD and serial output happen while dwelling at an end.  If they make us
 *    late for a departure we wait one more whole turn, which keeps the barrel
 *    angle -- and therefore the coverage pattern -- exact.
 *  - All the estimation and planning happens once per layer, at the right end.
 */

#include <stdio.h>
#include <stdlib.h>
#include <string.h>

#include "main.h"
#include "stepper.h"
#include "winder.h"
#include "wrap.h"
#include "wrap_model.h"
#include "wrap_ui.h"

extern Stepper barrelStepper;
extern Stepper carriageStepper;

// Which way is "left" in carriage steps?  Homing puts position 0 at the optical
// sensor and every position after that is positive; the Move Carriage screen
// labels the positive direction "Left".  So the left (small) end is further from
// home than the right end.  Change to (-1) if that is backwards on the machine.
#define LEFT_DIR            (+1)

#define AT_SPEED_FRACTION   0.9f                         // use a cell's reading only if at >= 90% speed
#define FIBER_OUT_CELLS     2                            // this many low-fiber cells in a row = fault
#define PARK_SPEED          (STEPS_PER_INCH / 2)         // carriage moves when not winding
#define LATE_MARGIN         (STEPS_PER_REVOLUTION / 100) // never schedule a departure closer than this
#define DWELL_SLACK         (STEPS_PER_REVOLUTION / 50)  // a little extra dwell to absorb jitter

volatile uint8_t wrapLimitTripped = 0;

static WrapConfig cfg;            // kept between wraps so edits are remembered until power-off
static int        cfgLoaded = 0;
static WrapModel  model;
static LayerPlan  plan;
static char       faultDetail[21];

// Where the barrel was when winding started, for unwinding after a fault.
static int        barrelStarted;
static int32_t    barrelStartPos;
static float      lastBarrelSpeed;     // steps/s, the speed it was last winding at

// A moment during the wrap: where the barrel was and how much fiber had gone out.
typedef struct {
    int32_t barrel;
    int32_t enc;
} Mark;


// ---------------------------------------------------------------------------
// Small helpers
// ---------------------------------------------------------------------------

// Signed distance from a to b, correct even if the counters wrap around.
static inline int32_t stepsBetween(int32_t a, int32_t b) { return (int32_t)((uint32_t)b - (uint32_t)a); }
static inline int32_t stepsAdd(int32_t a, int32_t d)     { return (int32_t)((uint32_t)a + (uint32_t)d); }

static Mark markNow(void) {
    Mark m = { getPosition(&barrelStepper), readEncoderValue() };
    return m;
}

// Carriage position (steps) of cell boundary b.  Boundary 0 = right end of the wrap.
static int32_t boundaryPos(int b) {
    float rightIn = cfg.rightEndIn;
    float fromRight = b * model.cellIn;
    return (int32_t)(rightIn * STEPS_PER_INCH + 0.5f) + LEFT_DIR * (int32_t)(fromRight * STEPS_PER_INCH + 0.5f);
}

// Checked continuously in every wait loop.  Cheap: a flag, two pins, a tick compare.
static WrapStatus pollSafety(void) {
    if (wrapLimitTripped)      return WRAP_LIMIT_SWITCH;
    if (isLeft() && isRight()) return WRAP_ABORTED;
    lightsService();
    return WRAP_OK;
}

static void stopAll(void) {
    stop(&carriageStepper);
    stop(&barrelStepper);
    waitUntilStopped(&carriageStepper);
    waitUntilStopped(&barrelStepper);
}

static WrapStatus waitCarriageStopped(void) {
    while (carriageStepper.mode != STOPPED) {
        WrapStatus s = pollSafety();
        if (s) return s;
    }
    return WRAP_OK;
}

// Move the carriage without winding considerations (positioning).
static WrapStatus moveCarriageTo(int32_t pos, float speed) {
    if (getPosition(&carriageStepper) == pos) return WRAP_OK;
    moveToPosition(&carriageStepper, speed, pos);
    return waitCarriageStopped();
}

// Wait until the barrel reaches an absolute position.
static WrapStatus waitForBarrel(int32_t target) {
    while (stepsBetween(getPosition(&barrelStepper), target) > 0) {
        WrapStatus s = pollSafety();
        if (s) return s;
    }
    return WRAP_OK;
}

static int gcd(int a, int b) {
    while (b) { int t = a % b; a = b; b = t; }
    return a;
}


// ---------------------------------------------------------------------------
// Turnarounds
// ---------------------------------------------------------------------------

// Make a planned departure safe: at least dwellRevs after arriving, and not in
// the past.  Only ever moves it by whole turns, so the barrel angle is kept.
static int32_t safeDeparture(int32_t planned, Mark arrived) {
    const int32_t minDwell = (int32_t)(cfg.dwellRevs * STEPS_PER_REVOLUTION);
    while (stepsBetween(arrived.barrel, planned) < minDwell ||
           stepsBetween(getPosition(&barrelStepper), planned) < LATE_MARGIN)
        planned = stepsAdd(planned, STEPS_PER_REVOLUTION);
    return planned;
}

// Dwell at one end until the barrel reaches `leaveAt`.  The fiber laid while
// dwelling went straight around (hoop), so it measures the end diameter, and it
// also proves fiber is still coming off the spool.
static WrapStatus dwellUntil(int end, Mark arrived, int32_t leaveAt) {
    WrapStatus s = waitForBarrel(leaveAt);
    if (s) return s;

    Mark now   = markNow();
    int32_t dy = stepsBetween(arrived.barrel, now.barrel);
    int32_t de = abs(stepsBetween(arrived.enc, now.enc));
    float revs = (float)dy / STEPS_PER_REVOLUTION;

    if (de < plan.minDePerRev[end] * revs) {
        long need = (long)(plan.minDePerRev[end] * revs);
        snprintf(faultDetail, sizeof(faultDetail), "%c dwell %ld<%ld", end == END_RIGHT ? 'R' : 'L', (long)de, need);
        printf("[wrap] FIBER: dwell at %s end, %ld barrel steps, encoder %ld counts, needed %ld\r\n",
               end == END_RIGHT ? "right" : "left", (long)dy, (long)de, need);
        return WRAP_FIBER_OUT;
    }
    modelHoopReading(&model, end, dy, de);
    return WRAP_OK;
}


// ---------------------------------------------------------------------------
// One pass
// ---------------------------------------------------------------------------

// Traverse from boundary `from` to boundary `to`.  At every cell boundary:
// read the barrel and encoder, check fiber is paying out, keep the reading if
// the carriage was at full speed across the cell, and set the next cell's speed.
// With a StepDetector (measurement pass, outbound) it also watches for the left
// shoulder and, once found, ends the pass one cell later.  passEnd = where it stopped.
static int passEnd;
static WrapStatus runPass(int from, int to, Mark *arrived, StepDetector *det) {
    const int step   = (to > from) ? 1 : -1;            // +1 = outbound, toward the left end
    const int posDir = step * LEFT_DIR;                 // carriage step direction
    int  cell        = (step > 0) ? from : from - 1;
    int  lowFiber    = 0;
    int  wasAtSpeed  = 0;                               // starting from rest
    Mark last        = markNow();

    moveToPosition(&carriageStepper, plan.carriageSpeed[cell], boundaryPos(to));

    for (int b = from + step; ; b += step) {
        const int32_t edge = boundaryPos(b);
        while ((getPosition(&carriageStepper) - edge) * posDir < 0) {
            WrapStatus s = pollSafety();
            if (s) return s;
        }

        // ---- at a cell boundary: integer bookkeeping only ----
        Mark    now     = markNow();
        int     atSpeed = carriageStepper.currentSpeed >= AT_SPEED_FRACTION * plan.carriageSpeed[cell];
        int32_t dy      = stepsBetween(last.barrel, now.barrel);
        int32_t de      = abs(stepsBetween(last.enc, now.enc));

        if (fiberLow(&plan, cell, de)) {
            if (++lowFiber >= FIBER_OUT_CELLS) {
                long need = (long)(plan.expectDe[cell] >> plan.fiberShift);
                snprintf(faultDetail, sizeof(faultDetail), "cell %d %ld<%ld", cell, (long)de, need);
                printf("[wrap] FIBER: pass, cell %d, %ld barrel steps, encoder %ld counts, needed %ld (expected %ld)\r\n",
                       cell, (long)dy, (long)de, need, (long)plan.expectDe[cell]);
                return WRAP_FIBER_OUT;
            }
        } else {
            lowFiber = 0;
        }
        if (atSpeed && wasAtSpeed) modelOfferSample(&model, &plan, cell, dy, de);

        last       = now;
        wasAtSpeed = atSpeed;

        // Measurement: on the left shoulder?  Then stop one cell further on.
        if (det && step > 0 && to > b + 1 &&
            stepDetectorFeed(det, cell, diameterFromReading(model.cellIn, dy, de))) {
            for (int stopAt = b + 1; stopAt < to; stopAt++)
                if (changeTarget(&carriageStepper, boundaryPos(stopAt))) { to = stopAt; break; }
        }
        if (b == to) break;

        cell += step;
        changeSpeed(&carriageStepper, plan.carriageSpeed[cell]);
    }

    WrapStatus s = waitCarriageStopped();               // it stops exactly on the end boundary
    *arrived = markNow();
    passEnd  = to;
    return s;
}


// ---------------------------------------------------------------------------
// One layer
// ---------------------------------------------------------------------------

// A layer is plan.circuits out-and-back passes.  Every circuit takes exactly the
// same number of barrel steps, `period` = q/circuits of a turn, with q sharing no
// factor with circuits.  So circuit k starts k*q/circuits of a turn after circuit
// 0 and the starts land on each of the `circuits` evenly-spaced angles exactly
// once: the passes lie side by side with no gaps.  The left-end departure is a
// fixed time after each start, so the return passes interleave the same way.
// Circuit 0 is used to measure how long each pass takes (in barrel steps); q is
// then the smallest that still gives >= dwellRevs at both ends.
static WrapStatus windLayer(int layer, Mark *at, int32_t firstDwell) {
    const int     n        = plan.circuits;
    const int32_t minDwell = (int32_t)(cfg.dwellRevs * STEPS_PER_REVOLUTION) + DWELL_SLACK;
    int32_t start0 = 0, outSteps = 0;
    int     q = 0;
    Mark    arrived = *at;
    WrapStatus s;

    for (int k = 0; k < n; k++) {
        uiShowCircuit(layer, k, n);                     // slow LCD write: do it before scheduling

        // ---- right end: wait for this circuit's start angle ----
        int32_t start;
        if (k == 0) {
            start = stepsAdd(arrived.barrel, firstDwell);
            if (stepsBetween(getPosition(&barrelStepper), start) < LATE_MARGIN)
                start = stepsAdd(getPosition(&barrelStepper), LATE_MARGIN);
            start0 = start;
        } else {
            int32_t offset = (int32_t)(((int64_t)k * q * STEPS_PER_REVOLUTION) / n);
            start = safeDeparture(stepsAdd(start0, offset), arrived);
        }
        if ((s = dwellUntil(END_RIGHT, arrived, start))) return s;

        // ---- outbound: right end -> left end ----
        StepDetector det;
        int measuring = (plan.kind == LAYER_MEASURE);
        if (measuring) stepDetectorInit(&det, cfg.stepMinIn);
        if ((s = runPass(plan.firstCell, plan.endCell, &arrived, measuring ? &det : 0))) return s;
        if (measuring) plan.endCell = passEnd;          // it stopped at the left shoulder
        if (k == 0) outSteps = stepsBetween(start, arrived.barrel);

        // ---- left end: leave a fixed time after this circuit started ----
        int32_t back = safeDeparture(stepsAdd(start, outSteps + minDwell), arrived);
        if ((s = dwellUntil(END_LEFT, arrived, back))) return s;

        // ---- return: left end -> right end ----
        if ((s = runPass(plan.endCell, plan.firstCell, &arrived, 0))) return s;

        if (k == 0 && n > 1) {
            int32_t backSteps = stepsBetween(back, arrived.barrel);
            int64_t needed    = (int64_t)outSteps + minDwell + backSteps + minDwell;
            q = (int)((needed * n + STEPS_PER_REVOLUTION - 1) / STEPS_PER_REVOLUTION);
            while (gcd(q, n) != 1) q++;
            printf("[wrap] layer %d: out %ld back %ld steps, circuit = %d/%d turn\r\n",
                   layer, (long)outSteps, (long)backSteps, q, n);
        }
    }
    *at = arrived;
    return WRAP_OK;
}


// ---------------------------------------------------------------------------
// All layers
// ---------------------------------------------------------------------------

static void logLayer(int layer, const ModelStats *st) {
    static const char *kind[] = { "measure", "fill", "full" };
    char add[10], r[10], l[10], rps[10];
    fmtFixed(add, sizeof(add), st->layerAddIn, 4);
    fmtFixed(r,   sizeof(r),   model.est[plan.firstCell], 3);
    fmtFixed(l,   sizeof(l),   model.est[plan.endCell - 1], 3);
    fmtFixed(rps, sizeof(rps), plan.barrelSpeed / STEPS_PER_REVOLUTION, 2);
    printf("[wrap] layer %d (%s) done: cells %d-%d rps %s  measured %d rejected %d  growth/layer %s  dia R %s L %s  full layers left %d\r\n",
           layer, kind[plan.kind], plan.firstCell, plan.endCell - 1, rps, st->measured, st->rejected, add, r, l,
           plan.layersLeft);
}

// After the measurement pass: report what it found -- serial gets every cell,
// the LCD shows the two shoulders and the valley for a couple of seconds.  We
// are dwelling at the right end, so keep watching the safety inputs meanwhile.
static WrapStatus showMeasurement(void) {
    char a[12], b[12], line[48];

    printf("[wrap] measured diameter, right to left, per %ld/1000 in cell (thousandths):",
           (long)(model.cellIn * 1000.0f + 0.5f));
    for (int i = 0; i < model.measuredEnd; i++) printf(" %d", (int)(model.est[i] * 1000.0f + 0.5f));
    printf("\r\n");

    if (model.regionStatus != REGION_OK) {
        printf("[wrap] %s\r\n", regionStatusText(model.regionStatus));
        snprintf(faultDetail, sizeof(faultDetail), "%s", regionStatusText(model.regionStatus));
        return WRAP_CONFIG_ERROR;
    }

    uiLine(0, "Measured:");
    fmtFixed(a, sizeof(a), model.rightDiaIn, 3);
    fmtFixed(b, sizeof(b), model.regionFirst * model.cellIn, 2);
    snprintf(line, sizeof(line), "R %s at %s", a, b);
    uiLine(1, line);
    printf("[wrap] right shoulder %s in, steps down at %s in", a, b);
    fmtFixed(a, sizeof(a), model.leftDiaIn, 3);
    fmtFixed(b, sizeof(b), model.regionEnd * model.cellIn, 2);
    snprintf(line, sizeof(line), "L %s at %s", a, b);
    uiLine(2, line);
    printf("; left shoulder %s in, steps up at %s in (from the right end)\r\n", a, b);
    uiLine(3, "Filling the valley");

    uint32_t until = HAL_GetTick() + 2000;
    while ((int32_t)(HAL_GetTick() - until) < 0) {
        WrapStatus s = pollSafety();
        if (s) return s;
    }
    return WRAP_OK;
}

static WrapStatus windAllLayers(int *layerOut) {
    const int32_t tieSteps = (int32_t)(cfg.tieRevs  * STEPS_PER_REVOLUTION);
    const int32_t minDwell = (int32_t)(cfg.dwellRevs * STEPS_PER_REVOLUTION) + DWELL_SLACK;
    WrapStatus s;

    lightsSet(LIGHT_WINDING);
    barrelStartPos  = getPosition(&barrelStepper);
    barrelStarted   = 1;
    lastBarrelSpeed = plan.barrelSpeed;
    stepperStart(&barrelStepper, plan.barrelSpeed, CW);
    Mark at = markNow();                                 // anchor wraps count as the first dwell

    for (int layer = 1; ; layer++) {
        *layerOut = layer;
        uiShowLayer(layer, &model, &plan);
        if ((s = windLayer(layer, &at, layer == 1 ? tieSteps : minDwell))) return s;

        // ---- end of layer, at the right end: estimate, then plan the next ----
        ModelStats st;
        modelUpdate(&model, &cfg, &plan, &st);
        logLayer(layer, &st);
        if (plan.kind == LAYER_MEASURE && (s = showMeasurement())) return s;
        int r = modelPlanLayer(&model, &cfg, &plan);
        if (r == PLAN_IMPOSSIBLE) {
            snprintf(faultDetail, sizeof(faultDetail), "Tow too wide/passes");
            return WRAP_CONFIG_ERROR;
        }
        if (r == PLAN_COMPLETE) break;

        changeSpeed(&barrelStepper, plan.barrelSpeed);
        lastBarrelSpeed = plan.barrelSpeed;

        // The next layer may turn around further in: move there (laying fiber as we go).
        int32_t newRight = boundaryPos(plan.firstCell);
        if (getPosition(&carriageStepper) != newRight) {
            if ((s = moveCarriageTo(newRight, plan.carriageSpeed[plan.firstCell]))) return s;
            at = markNow();
        }
    }

    // Finished: tie-off hoop wraps where we stand, then stop the barrel.
    uiMessage("Tying off", NULL, NULL, NULL);
    if ((s = waitForBarrel(stepsAdd(at.barrel, tieSteps)))) return s;
    stop(&barrelStepper);
    waitUntilStopped(&barrelStepper);
    return WRAP_COMPLETE;
}


// ---------------------------------------------------------------------------
// Setup
// ---------------------------------------------------------------------------

static const char *checkSettings(void) {
    const char *problem = wrapCheckConfig(&cfg);
    if (problem) return problem;

    int32_t maxPos = (int32_t)(CARRIAGE_MAX_TRAVEL_IN * STEPS_PER_INCH);
    int32_t right  = (int32_t)(cfg.rightEndIn * STEPS_PER_INCH);
    int32_t left   = right + LEFT_DIR * (int32_t)(cfg.maxLengthIn * STEPS_PER_INCH);
    if (right < 0 || left < 0 || right > maxPos || left > maxPos) return "Past carriage travel";
    return 0;
}

static WrapStatus ensureHomed(void) {
    if (carriageLocationKnown) return WRAP_OK;
    lightsSet(LIGHT_WAITING);
    uiMessage("Wrap", "Carriage not homed", "C = home now", "L+R = cancel");
    if (!uiWaitForCenter()) return WRAP_ABORTED;
    lightsSet(LIGHT_SETUP);
    homeCarriage();
    return carriageLocationKnown ? WRAP_OK : WRAP_NOT_HOMED;
}

static WrapStatus prepare(void) {
    lightsSet(LIGHT_SETUP);
    WrapStatus h = ensureHomed();
    if (h) return h;

    if (!uiEditConfig(&cfg)) return WRAP_ABORTED;

    const char *problem = checkSettings();
    if (problem) {
        snprintf(faultDetail, sizeof(faultDetail), "%s", problem);
        return WRAP_CONFIG_ERROR;
    }

    modelInit(&model, &cfg);
    int r = modelPlanLayer(&model, &cfg, &plan);
    if (r <= 0) {
        snprintf(faultDetail, sizeof(faultDetail), r == PLAN_COMPLETE ? "Nothing to wind" : "Tow too wide");
        return WRAP_CONFIG_ERROR;
    }

    lightsSet(LIGHT_SETUP);
    uiMessage("Wrap", "Moving to right end", "Stand clear", NULL);
    WrapStatus s = moveCarriageTo(boundaryPos(plan.firstCell), PARK_SPEED);
    if (s) return s;

    lightsSet(LIGHT_WAITING);
    uiMessage("Attach fiber at the", "right end of barrel", "C = start winding", "L+R = cancel");
    if (!uiWaitForCenter()) return WRAP_ABORTED;
    return WRAP_OK;
}


// ---------------------------------------------------------------------------
// Unwind after a fault
// ---------------------------------------------------------------------------

// Turn the barrel back to where it was when winding started, at twice the last
// winding speed, while the carriage moves to the unwind position (default 4"
// left of home) so the fiber comes off clear.  If a limit switch tripped the
// carriage position is unknown, so then only the barrel moves.
// Left+Right stops both early.
static void unwindBarrel(void) {
    int32_t back = stepsBetween(barrelStartPos, getPosition(&barrelStepper));
    if (back == 0) return;

    char turns[12], line[48];
    fmtFixed(turns, sizeof(turns), (float)back / STEPS_PER_REVOLUTION, 1);
    snprintf(line, sizeof(line), "%s turns back", turns);
    int moveCarriage = carriageLocationKnown && !wrapLimitTripped;
    lightsSet(LIGHT_SETUP);                              // moving: stand clear
    uiMessage("Unwinding barrel", line,
              moveCarriage ? "Carriage to unwind pos" : "Carriage stays put", "L+R = stop");

    float speed = 2.0f * (lastBarrelSpeed > 0.0f ? lastBarrelSpeed : cfg.barrelRps * STEPS_PER_REVOLUTION);
    if (moveCarriage) {
        int32_t pos = LEFT_DIR * (int32_t)(cfg.unwindPosIn * STEPS_PER_INCH + 0.5f);
        if (getPosition(&carriageStepper) != pos) moveToPosition(&carriageStepper, PARK_SPEED, pos);
    }
    moveToPosition(&barrelStepper, speed, barrelStartPos);
    int stopped = 0;
    while (barrelStepper.mode != STOPPED || carriageStepper.mode != STOPPED) {
        if (!stopped && isLeft() && isRight()) {
            stop(&barrelStepper);
            stop(&carriageStepper);
            stopped = 1;
        }
        lightsService();
    }
    while (isLeft() || isRight()) {}                     // let go of the buttons

    lightsSet(LIGHT_WAITING);
    uiMessage(stopped ? "Unwind stopped" : "Unwind finished", NULL, NULL, "C = menu");
    uiWaitForCenter();
}


// ---------------------------------------------------------------------------
// End of a run (both kinds): stop, report, offer to unwind
// ---------------------------------------------------------------------------

static WrapStatus finishRun(WrapStatus s, int layer) {
    if (s != WRAP_COMPLETE) stopAll();
    if (s == WRAP_LIMIT_SWITCH) carriageLocationKnown = 0;   // drives were cut: steps were lost

    if (s == WRAP_ABORTED && layer == 0) return s;            // cancelled during setup: back to menu
    int canUnwind = barrelStarted && s != WRAP_COMPLETE;
    if (uiShowResult(s, layer, faultDetail, canUnwind)) unwindBarrel();
    return s;
}


// ---------------------------------------------------------------------------
// wrap()
// ---------------------------------------------------------------------------

WrapStatus wrap(void) {
    if (!cfgLoaded) {
        wrapDefaultConfig(&cfg);
        cfgLoaded = 1;
    }
    faultDetail[0]   = 0;
    wrapLimitTripped = 0;
    barrelStarted    = 0;

    // The barrel must be at rest before stepperStart() (it halts otherwise).
    stop(&barrelStepper);
    waitUntilStopped(&barrelStepper);

    int layer = 0;
    WrapStatus s = prepare();
    if (s == WRAP_OK) s = windAllLayers(&layer);

    return finishRun(s, layer);
}


// ---------------------------------------------------------------------------
// wrapBarrel(): the plain version -- no measuring, no shoulders, no fill.
// The operator gives the length and the number of layers; every layer runs the
// full length from the right end.  The diameter estimate (from the encoder)
// only keeps the carriage speed right as the part grows, and goes to serial.
// ---------------------------------------------------------------------------

static WrapStatus askBarrelJob(float *lengthIn, int *layers) {
    float maxLen = CARRIAGE_MAX_TRAVEL_IN - cfg.rightEndIn;
    if (maxLen > WRAP_MAX_LENGTH_IN) maxLen = WRAP_MAX_LENGTH_IN;
    float len = 16.0f, n = 30.0f;
    if (len > maxLen) len = maxLen;

    if (!uiAskNumber("Wrap length, in", &len, 0.25f, 1.0f, maxLen, 2)) return WRAP_ABORTED;
    if (!uiAskNumber("Number of layers", &n, 1.0f, 1.0f, 200.0f, 0))   return WRAP_ABORTED;
    *lengthIn = len;
    *layers   = (int)(n + 0.5f);
    return WRAP_OK;
}

// Serial line per layer: estimated diameter along the part.
static void logBarrelLayer(int layer, int total, const ModelStats *st) {
    char avg[12], r[12], l[12], add[12];
    float sum = 0.0f;
    int   n = 0;
    for (int i = 1; i < model.nCells - 1; i++) { sum += model.est[i]; n++; }   // ends carry hoop wraps
    fmtFixed(avg, sizeof(avg), n ? sum / n : model.est[0], 3);
    fmtFixed(r,   sizeof(r),   model.est[1], 3);
    fmtFixed(l,   sizeof(l),   model.est[model.nCells - 2], 3);
    fmtFixed(add, sizeof(add), st->layerAddIn, 4);
    printf("[barrel] layer %d/%d done: est dia avg %s (right %s, left %s), growth/layer %s, cells measured %d\r\n",
           layer, total, avg, r, l, add, st->measured);
}

static float averageDia(void) {
    float sum = 0.0f;
    for (int i = 0; i < model.nCells; i++) sum += model.est[i];
    return sum / model.nCells;
}

static WrapStatus windBarrelLayers(const WrapConfig *bcfg, int layers, int *layerOut) {
    const int32_t tieSteps = (int32_t)(cfg.tieRevs  * STEPS_PER_REVOLUTION);
    const int32_t minDwell = (int32_t)(cfg.dwellRevs * STEPS_PER_REVOLUTION) + DWELL_SLACK;
    WrapStatus s;

    lightsSet(LIGHT_WINDING);
    barrelStartPos  = getPosition(&barrelStepper);
    barrelStarted   = 1;
    lastBarrelSpeed = plan.barrelSpeed;
    stepperStart(&barrelStepper, plan.barrelSpeed, CW);
    Mark at = markNow();                                 // anchor wraps count as the first dwell

    for (int layer = 1; layer <= layers; layer++) {
        *layerOut = layer;
        if (layer > 1) {
            if (modelPlanBarrelLayer(&model, bcfg, &plan, 0) == PLAN_IMPOSSIBLE) {
                snprintf(faultDetail, sizeof(faultDetail), "Tow too wide/passes");
                return WRAP_CONFIG_ERROR;
            }
            changeSpeed(&barrelStepper, plan.barrelSpeed);
            lastBarrelSpeed = plan.barrelSpeed;
        }
        uiShowCircuit(layer, 0, plan.circuits);
        uiShowBarrel(bcfg->maxLengthIn, averageDia());
        if ((s = windLayer(layer, &at, layer == 1 ? tieSteps : minDwell))) return s;

        ModelStats st;
        modelUpdate(&model, bcfg, &plan, &st);
        logBarrelLayer(layer, layers, &st);
    }

    uiMessage("Tying off", NULL, NULL, NULL);
    if ((s = waitForBarrel(stepsAdd(at.barrel, tieSteps)))) return s;
    stop(&barrelStepper);
    waitUntilStopped(&barrelStepper);
    return WRAP_COMPLETE;
}

WrapStatus wrapBarrel(void) {
    if (!cfgLoaded) {
        wrapDefaultConfig(&cfg);
        cfgLoaded = 1;
    }
    faultDetail[0]   = 0;
    wrapLimitTripped = 0;
    barrelStarted    = 0;
    stop(&barrelStepper);
    waitUntilStopped(&barrelStepper);

    int        layer = 0, layers = 0;
    float      lengthIn = 0.0f;
    WrapConfig bcfg = cfg;
    WrapStatus s;

    lightsSet(LIGHT_SETUP);
    s = ensureHomed();
    if (!s) s = askBarrelJob(&lengthIn, &layers);
    if (!s) {
        bcfg.maxLengthIn = lengthIn;
        const char *problem = wrapCheckConfig(&bcfg);
        if (problem || !modelInit(&model, &bcfg)) {
            snprintf(faultDetail, sizeof(faultDetail), "%s", problem ? problem : "Bad length");
            s = WRAP_CONFIG_ERROR;
        } else if (modelPlanBarrelLayer(&model, &bcfg, &plan, 1) == PLAN_IMPOSSIBLE) {
            snprintf(faultDetail, sizeof(faultDetail), "Tow too wide");
            s = WRAP_CONFIG_ERROR;
        }
    }
    if (!s) {
        uiSetTotalLayers(layers);
        printf("[barrel] length %ld/100 in, %d layers, start dia guess %ld/1000 in\r\n",
               (long)(lengthIn * 100.0f + 0.5f), layers, (long)(bcfg.mandrelDiaIn * 1000.0f + 0.5f));
        uiMessage("Wrap Barrel", "Moving to right end", "Stand clear", NULL);
        s = moveCarriageTo(boundaryPos(0), PARK_SPEED);
    }
    if (!s) {
        lightsSet(LIGHT_WAITING);
        uiMessage("Attach fiber at the", "right end of barrel", "C = start winding", "L+R = cancel");
        if (!uiWaitForCenter()) s = WRAP_ABORTED;
    }
    if (!s) s = windBarrelLayers(&bcfg, layers, &layer);

    uiSetTotalLayers(0);
    return finishRun(s, layer);
}
