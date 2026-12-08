#include "tracker.h"
#include "photo.h"
#include "servo.h"
#include <stdint.h>
#include <stdbool.h>

/* Sensor layout, looking at the front of the panel (facing the sun):
 *
 *   +-------------------------------------------------+
 *   | +------+                               +------+ |
 *   | | PD 1 |  top-left       top-right     | PD 2 | |
 *   | +------+                               +------+ |
 *   |   +-------------------+ +-------------------+   |
 *   |   |                   | |                   |   |
 *   |   |                   | |                   |   |
 *   |   |    SOLAR PANEL    | |    SOLAR PANEL    |   |
 *   |   |         A         | |         B         |   |
 *   |   |                   | |                   |   |
 *   |   |                   | |                   |   |
 *   |   +-------------------+ +-------------------+   |
 *   | +------+                               +------+ |
 *   | | PD 3 |  bottom-left   bottom-right   | PD 4 | |
 *   | +------+                               +------+ |
 *   +-------------------------------------------------+
 *
 *   pan  (SERVO_1): left half  (PD1 + PD3)  vs  right half  (PD2 + PD4)
 *   tilt (SERVO_2): top half   (PD1 + PD2)  vs  bottom half (PD3 + PD4)
 *
 * Change the defines below if the sensors end up mounted elsewhere.
 */
// sensor positions (see diagram): change if the sensors move
#define TOP_LEFT        PHOTO_1
#define TOP_RIGHT       PHOTO_2
#define BOT_LEFT        PHOTO_3
#define BOT_RIGHT       PHOTO_4


// turn direction: flip to (-1) if that servo turns away from the light
#define PAN_DIR         (+1)    // +1: angle up turns toward the right
#define TILT_DIR        (+1)    // +1: angle up turns toward the top

// tuning
#define MIN_LIGHT_MV    100     // sum of all 4 PDs below this: too dark, hold
#define DEADBAND_PCT    10      // halves within this % of each other: balanced, hold (was 5: hunted on noise)
#define STEP_DEG        2       // degrees per step

// safe servo range: narrow these once the linkage is built so it can't bind
#define PAN_MIN_DEG     0
#define PAN_MAX_DEG     180
#define TILT_MIN_DEG    0
#define TILT_MAX_DEG    180

void tracker_init(void) {
    servo_set_target_angle(SERVO_1, 90u);
    servo_set_target_angle(SERVO_2, 90u);
}

// advance the servo one step
static bool servo_step(servo_t servo, int dir, int min_deg, int max_deg) {
    int16_t old_angle = (int16_t)servo_get_target_angle(servo);
    int16_t angle = old_angle + dir * STEP_DEG;

    // keeps within bounds or exit if commanded angle already met
    if (angle < min_deg) angle = min_deg;
    if (angle > max_deg) angle = max_deg;
    if (angle == old_angle) return false;

    // move is possible, set angle and return true
    servo_set_target_angle(servo, (uint8_t)angle);
    return true;
}


bool tracker_step(void) {
    // read all pd, access from global photo_mv[] (defined in app.c)
    photo_read_all_mV();

    uint32_t tl = photo_mv[TOP_LEFT];
    uint32_t tr = photo_mv[TOP_RIGHT];
    uint32_t bl = photo_mv[BOT_LEFT];
    uint32_t br = photo_mv[BOT_RIGHT];

    // enough light to track: sum of all 4 PDs at least MIN_LIGHT_MV
    if (tl + tr + bl + br < MIN_LIGHT_MV) {
        return false;
    }

    bool moved = false;

    uint32_t left  = tl + bl;
    uint32_t right = tr + br;
    uint32_t top = tl + tr;
    uint32_t bot = bl + br;

    // "x is more than DEADBAND_PCT brighter than y"  ->  x * 100 > y * (100 + DEADBAND_PCT)
    // (both sides scaled by 100 so the 1.05 factor stays an integer)

    // pan: servo 1, left half vs right half
    uint32_t left_x105  = left  * (100 + DEADBAND_PCT);   // left  + 5%, scaled by 100
    uint32_t right_x105 = right * (100 + DEADBAND_PCT);   // right + 5%, scaled by 100

    // pan to right (positive)
    if (right * 100 > left_x105) {
        moved |= servo_step(SERVO_1, PAN_DIR, PAN_MIN_DEG, PAN_MAX_DEG);
    }

    // pan to left (negative)
    else if (left * 100 > right_x105) {
        moved |= servo_step(SERVO_1, -PAN_DIR, PAN_MIN_DEG, PAN_MAX_DEG);
    }

    // tilt: servo 2, top half vs bottom half
    uint32_t top_x105 = top * (100 + DEADBAND_PCT);
    uint32_t bot_x105 = bot * (100 + DEADBAND_PCT);

    // tilt to top (positive)
    if (top * 100 > bot_x105) {
        moved |= servo_step(SERVO_2, TILT_DIR, TILT_MIN_DEG, TILT_MAX_DEG);
    }

    // tilt to bottom (negative)
    else if (bot * 100 > top_x105) {
        moved |= servo_step(SERVO_2, -TILT_DIR, TILT_MIN_DEG, TILT_MAX_DEG);
    }

    return moved;
}