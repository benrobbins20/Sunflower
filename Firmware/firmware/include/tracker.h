#ifndef TRACKER_H
#define TRACKER_H
#include <stdbool.h>

void tracker_init(void);
bool tracker_step(void);   /* read sensors, nudge servos; true if it moved */

#endif