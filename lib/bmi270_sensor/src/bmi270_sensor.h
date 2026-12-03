#ifndef BMI270_SENSOR_H
#define BMI270_SENSOR_H

#include <SparkFun_BMI270_Arduino_Library.h>
#include <SPI.h>

struct bmi270_data
{
  float acceleration_x;
  float acceleration_y;
  float acceleration_z;
  float gyro_x;
  float gyro_y;
  float gyro_z;
  float temperature_c;
};

class bmi270_sensor
{
public:
  explicit bmi270_sensor(uint8_t cs_pin = 2,
                         uint32_t spi_clock_frequency = 100000,
                         uint8_t accelerometer_odr = BMI2_ACC_ODR_100HZ,
                         uint8_t gyroscope_odr = BMI2_GYR_ODR_200HZ);

  int8_t begin();
  void prepare_for_sleep();
  void restore_after_sleep();
  bool read_data(bmi270_data& data);

private:
  BMI270 sensor;
  uint8_t cs_pin;
  uint32_t spi_clock_frequency;
  uint8_t accelerometer_odr;
  uint8_t gyroscope_odr;
};

#endif
