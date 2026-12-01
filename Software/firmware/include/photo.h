#ifndef PHOTO_H
#define PHOTO_H
#include <stdint.h>

typedef enum {
    PHOTO_1 = 0,
    PHOTO_2,
    PHOTO_3,
    PHOTO_4,
    PHOTO_COUNT // index trick, keep count at end for the array size
} photo_t;

extern volatile uint32_t photo_mv[PHOTO_COUNT];

void photo_init(void);
int  photo_read_mV(photo_t sensor, uint32_t *mv);
int photo_read_all_mV(void);
void photo_dump(void);

#endif
