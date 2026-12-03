#ifndef BNO055_SENSOR_H
#define BNO055_SENSOR_H

#include <Adafruit_BNO055.h>

struct bno055_data
{
  float orientation_x;
  float orientation_y;
  float orientation_z;
};

class bno055_sensor
{
public:
  explicit bno055_sensor(uint8_t address = 0x28);

  bool begin();
  bool read_data(bno055_data& data);

private:
  Adafruit_BNO055 sensor;
};

#endif
