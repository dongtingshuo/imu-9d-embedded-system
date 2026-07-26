#include "data_filter.h"
#include "kalman_filter.h"

#include <assert.h>
#include <math.h>
#include <stddef.h>
#include <stdint.h>

int main(void)
{
    int16_t window[5] = {0};
    assert(window_filter(10, window, 5U) == 2);
    assert(window_filter(20, window, 5U) == 6);
    assert(window_filter(42, NULL, 0U) == 42);

    int32_t values[] = {5, -1, 5, 2, 0};
    bubblesort(values, 5U);
    assert(values[0] == -1);
    assert(values[1] == 0);
    assert(values[2] == 2);
    assert(values[3] == 5);
    assert(values[4] == 5);
    bubblesort(NULL, 0U);

    float low_pass = 0.0f;
    LowPassFilter_RC(1.0f, &low_pass);
    assert(isfinite(low_pass));
    assert(low_pass > 0.0f && low_pass < 1.0f);

    float high_pass = 0.0f;
    high_pass_filter(1.0f, &high_pass);
    assert(isfinite(high_pass));

    kalman_init();
    loop_kalman(0.0f, 90.0f, KALMAN_DT);
    assert(isfinite(kalman_this_time.x));
    assert(kalman_this_time.x > 0.0f && kalman_this_time.x < 90.0f);
    const float first_estimate = kalman_this_time.x;
    loop_kalman(0.0f, 90.0f, KALMAN_DT);
    assert(kalman_this_time.x >= first_estimate);
    return 0;
}
