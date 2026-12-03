#include "bq27441_fuel_gauge.h"

bq27441_fuel_gauge::bq27441_fuel_gauge(TwoWire& wire, uint8_t address,
                                       uint16_t design_capacity_mah)
  : wire(wire),
    address(address),
    design_capacity_mah(design_capacity_mah)
{
  (void)address;
}

bool bq27441_fuel_gauge::begin()
{
  if (!gauge.begin())
  {
    return false;
  }

  if (!gauge.setCapacity(design_capacity_mah))
  {
    return false;
  }

  return gauge.voltage() > 0 && gauge.soc(FILTERED) <= 100;
}

bool bq27441_fuel_gauge::read_status(battery_status& status)
{
  status.state_of_charge = gauge.soc(FILTERED);
  //status.voltage_mv = gauge.voltage();
  //status.remaining_capacity_mah = gauge.capacity(REMAIN);
  //status.full_charge_capacity_mah = gauge.capacity(FULL);
  //status.average_current_ma = gauge.current(AVG);

  return status.state_of_charge > 0;
}
