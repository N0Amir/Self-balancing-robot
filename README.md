# Self-Balancing Robot (Arduino Nano, C)

Двоколісний самобалансуючий робот на **Arduino Nano (ATmega328P)** з фільтром Калмана, PID-регулятором та юніт-тестами на GoogleTest. Прошивка написана на чистому C без динамічної пам’яті (`malloc`).

https://github.com/user-attachments/assets/0cd34f5f-584f-47a7-a58b-b0af80f9dbc6





## Апаратна частина
* **Мікроконтролер:** Arduino Nano (ATmega328P)
* **IMU:** MPU6050 (I2C, адреса `0x68`)
* **Драйвер моторів:** TB6612FNG
* **Мотори:** GA12-N20 (з редуктором)

## Структура проєкту
* `firmware/self_balancing_robot/` — основний скетч та модульна прошивка:
  * `src/control/` — фільтр Калмана (`kalman.c/h`) і PID-регулятор (`pid.c/h`)
  * `src/drivers/` — драйвери IMU, моторів, UART і телеметрії
  * `src/hal/` — апаратна абстракція I2C
  * `src/config.h`, `src/common_types.h` — піни, коефіцієнти та спільні типи
* `tests/` — юніт-тести GoogleTest для `kalman` і `pid`
* `tools/` — скрипт збірки `build_sketch.sh`
* `docs/` — детальна архітектура та опис модулів

## Збірка прошивки (WSL / Linux)
```bash
chmod +x tools/build_sketch.sh
./tools/build_sketch.sh
