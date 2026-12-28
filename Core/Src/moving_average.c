/*
 * moving_average.c
 *
 *  Created on: 2026. 12. 19.
 *      Author: Jung-JJ
 */


#include "moving_average.h"
#include <string.h>

void MovingAverage_Init(MovingAverage_t *filter)
{
    memset(filter, 0, sizeof(*filter));
}

float MovingAverage_Update(MovingAverage_t *filter,
                           float input)
{
    /* 가장 오래된 데이터 제거 */
    filter->sum -= filter->buffer[filter->index];

    /* 새로운 데이터 저장 */
    filter->buffer[filter->index] = input;

    /* 새로운 데이터 합산 */
    filter->sum += input;

    /* 인덱스 이동 */
    filter->index++;

    if (filter->index >= MA_SIZE)
    {
        filter->index = 0U;
    }

    /* 초기 샘플 개수 관리 */
    if (filter->count < MA_SIZE)
    {
        filter->count++;
    }

    return filter->sum / (float)filter->count;
}
