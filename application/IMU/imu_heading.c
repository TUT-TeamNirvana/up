#include "IMU.h"
#include "main.h"
#include <math.h>
#include <string.h>

static IMUHeading_t heading;
static uint32_t valid_since;

void IMU_HeadingReset(void)
{
    uint32_t mask = __get_PRIMASK();
    __disable_irq();
    uint32_t epoch = heading.epoch + 1U;
    heading = (IMUHeading_t){.epoch = epoch};
    valid_since = 0;
    __set_PRIMASK(mask);
}

void IMU_HeadingPublish(float yaw, float rate, bool solution_valid, uint32_t sample_ms)
{
    bool valid =
        solution_valid && isfinite(yaw) && fabsf(yaw) <= 3.142f && isfinite(rate) && fabsf(rate) <= 35.0f;
    uint32_t mask = __get_PRIMASK();
    __disable_irq();
    bool gap = heading.samples && (uint32_t)(sample_ms - heading.sample_ms) > IMU_HEADING_MAX_GAP_MS;
    if (!valid || gap)
    {
        if (heading.samples)
            heading.epoch++;
        heading.samples = heading.ready = 0;
    }
    if (valid)
    {
        if (!heading.samples)
            valid_since = sample_ms;
        if (heading.samples != UINT32_MAX)
            heading.samples++;
        heading.yaw_rad = yaw;
        heading.yaw_rate_rad_s = rate;
        heading.sample_ms = sample_ms;
        heading.ready = (uint32_t)(sample_ms - valid_since) >= IMU_HEADING_WARMUP_MS;
    }
    __set_PRIMASK(mask);
}

bool IMU_ReadHeading(IMUHeading_t *out)
{
    if (out == NULL)
        return false;
    uint32_t mask = __get_PRIMASK();
    __disable_irq();
    *out = heading;
    __set_PRIMASK(mask);
    out->ready =
        out->ready && out->samples && (uint32_t)(HAL_GetTick() - out->sample_ms) < IMU_HEADING_MAX_AGE_MS;
    return out->ready != 0;
}
