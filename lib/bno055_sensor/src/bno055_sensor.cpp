#include "bno055_sensor.h"

bno055_sensor::bno055_sensor(uint8_t address)
  : sensor(1, address)
{
}

bool bno055_sensor::begin()
{
  return sensor.begin();
}

bool bno055_sensor::read_data(bno055_data& data)
{
  sensors_event_t event;
  sensor.getEvent(&event, Adafruit_BNO055::VECTOR_EULER);
  data.orientation_x = event.orientation.x;
  data.orientation_y = event.orientation.y;
  data.orientation_z = event.orientation.z;
  return true;
}
