/*
 * moving_average.h
 *
 *  Created on: 2026. 12. 19.
 *      Author: Jung-JJ
 */

#ifndef INC_MOVING_AVERAGE_H_
#define INC_MOVING_AVERAGE_H_

#include <stdint.h>

#define MA_SIZE 32U

typedef struct
{
    float buffer[MA_SIZE];
    float sum;

    uint32_t index;
    uint32_t count;

} MovingAverage_t;

void MovingAverage_Init(MovingAverage_t *filter);

float MovingAverage_Update(MovingAverage_t *filter,
                           float input);

#endif /* INC_MOVING_AVERAGE_H_ */
