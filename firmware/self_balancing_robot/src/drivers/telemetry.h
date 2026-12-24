#ifndef TELEMETRY_H
#define TELEMETRY_H

#include <stdint.h>
#include <stddef.h>
#include <stdbool.h>

#include "../common_types.h"
#include "../config.h"

#ifdef __cplusplus
extern "C" {
#endif

#define TELEMETRY_LINE_MAX 64U

#define TELEMETRY_FLOAT_SCALE 100

typedef struct {
    uint16_t loop_counter;
    uint32_t timestamp_ms;
    float angle_acc_deg;
    float angle_kalman_deg;
    float gyro_rate_dps;
    float pid_output;
    robot_state_t state;
} telemetry_t;

void telemetry_init(telemetry_t *tlm);
bool telemetry_tick(telemetry_t *tlm);
size_t telemetry_format_header(char *buf, size_t buf_len);
size_t telemetry_format_record(const telemetry_t *rec, char *buf, size_t buf_len);

#ifdef __cplusplus
}
#endif

#endif