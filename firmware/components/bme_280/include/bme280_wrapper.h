#ifndef _BME280_WRAPPER_H
#define _BME280_WRAPPER_H

#include <stdbool.h>
#include "bme280_defs.h"
#include "bme280.h"



/* I2C setup */
void i2c_init(void);
void i2c_scan(void);

/* BME280 lifecycle */
void bme280_i2c_init(void);
bool bme280_i2c_config_and_init(void);
bool bme280_settings(uint8_t mode);
bool bme280_start(uint8_t mode);


typedef struct
{
    float temperature_c;
    float humidity_pct;
    float pressure_hpa;
    bool valid;             // false if the sensor read failed
}bme280_values_t;

bool bme280_read_values(bme280_values_t *out);

/* Sensor read */
void read_bme(void);

#endif 

