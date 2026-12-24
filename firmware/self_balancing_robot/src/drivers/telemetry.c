#include "telemetry.h"
#include <stdio.h>

static int32_t to_fixed(float x)
{
    float scaled = x * (float)TELEMETRY_FLOAT_SCALE;
    return (int32_t)(scaled > 0.0f ? scaled + 0.5f : scaled - 0.5f);
}
void telemetry_init(telemetry_t *tlm)
{
    if (tlm == NULL) {
        return;
    }
    tlm->loop_counter = 0U;
    tlm->timestamp_ms = 0U;
    tlm->angle_acc_deg = 0.0f;
    tlm->angle_kalman_deg = 0.0f;
    tlm->gyro_rate_dps = 0.0f;
    tlm->pid_output = 0.0f;
    tlm->state = ROBOT_STATE_INIT;
}
bool telemetry_tick(telemetry_t *tlm)
{
    if (tlm == NULL) {
        return false;
    }
    tlm->loop_counter++;
    tlm->timestamp_ms += LOOP_PERIOD_MS;
    return (tlm->loop_counter % TELEMETRY_EVERY_N_LOOPS) == 0U;
}
size_t telemetry_format_header(char *buf, size_t buf_len)
{
    if (buf == NULL || buf_len == 0U) {
        return 0U;
    }
    int n = snprintf(buf, buf_len,
                    "n,t_ms,acc_deg,kal_deg,gyro_dps,pid,state\n");
    if (n < 0 || (size_t)n >= buf_len) {
        return 0U;
    }
    return (size_t)n;
}
size_t telemetry_format_record(const telemetry_t *rec, char *buf, size_t buf_len)
{
    if (rec == NULL || buf == NULL || buf_len == 0U) {
        return 0U;
    }
    int n = snprintf(buf, buf_len,
                     "%u,%lu,%ld,%ld,%ld,%ld,%d\n",
                     (unsigned)rec->loop_counter,
                     (unsigned long)rec->timestamp_ms,
                     (long)to_fixed(rec->angle_acc_deg),
                     (long)to_fixed(rec->angle_kalman_deg),
                     (long)to_fixed(rec->gyro_rate_dps),
                     (long)to_fixed(rec->pid_output),
                     (int)rec->state);
    if (n < 0 || (size_t)n >= buf_len) {
        return 0U;
    }
    return (size_t)n;
}