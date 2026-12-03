#ifndef BQ27441_FUEL_GAUGE_H
#define BQ27441_FUEL_GAUGE_H

#include <Arduino.h>
#include <Wire.h>
#include <SparkFunBQ27441.h>

struct battery_status
{
  uint16_t state_of_charge;
  uint16_t voltage_mv;
  uint16_t remaining_capacity_mah;
  uint16_t full_charge_capacity_mah;
  int16_t average_current_ma;
};

class bq27441_fuel_gauge
{
public:
  explicit bq27441_fuel_gauge(TwoWire& wire = Wire,
                              uint8_t address = 0x55,
                              uint16_t design_capacity_mah = 250);

  bool begin();
  bool read_status(battery_status& status);

private:
  TwoWire& wire;
  uint8_t address;
  uint16_t design_capacity_mah;
  BQ27441 gauge;
};

#endif
