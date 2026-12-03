#include "bmi270_sensor.h"

bmi270_sensor::bmi270_sensor(uint8_t cs_pin,
                             uint32_t spi_clock_frequency,
                             uint8_t accelerometer_odr,
                             uint8_t gyroscope_odr)
  : cs_pin(cs_pin),
    spi_clock_frequency(spi_clock_frequency),
    accelerometer_odr(accelerometer_odr),
    gyroscope_odr(gyroscope_odr)
{
}

int8_t bmi270_sensor::begin()
{
  SPI.setPins(9, 8, 10);
  SPI.setDataMode(SPI_MODE0);
  SPI.begin();

  int8_t result = sensor.beginSPI(cs_pin, spi_clock_frequency, SPI);
  if (result != BMI2_OK)
  {
    return result;
  }

  result = sensor.setAccelODR(accelerometer_odr);
  if (result != BMI2_OK)
  {
    return result;
  }

  return sensor.setGyroODR(gyroscope_odr);
}

bool bmi270_sensor::read_data(bmi270_data& data)
{
  if (sensor.getSensorData() != 0)
  {
    return false;
  }

  if (sensor.getTemperature(&data.temperature_c) != 0)
  {
    data.temperature_c = 0.0f;
  }

  data.acceleration_x = sensor.data.accelX;
  data.acceleration_y = sensor.data.accelY;
  data.acceleration_z = sensor.data.accelZ;
  data.gyro_x = sensor.data.gyroX;
  data.gyro_y = sensor.data.gyroY;
  data.gyro_z = sensor.data.gyroZ;
  return true;
}
