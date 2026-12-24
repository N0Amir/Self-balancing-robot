#ifndef MOTORS_H
#define MOTORS_H

#include "../common_types.h"

#ifdef __cplusplus
extern "C" {
#endif

// Налаштування пінів TB6612FNG та початкова зупинка моторів
status_t Motors_Init(void);

// Застосування команди швидкості та напрямку для обох коліс
status_t Motors_Apply(const motor_cmd_t *cmd);

// Миттєва зупинка обох моторів
void Motors_Stop(void);

#ifdef __cplusplus
}
#endif

#endif // MOTORS_H