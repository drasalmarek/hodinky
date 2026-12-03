
#include <Arduino.h>
#include <bluefruit.h>
#include <bno055_sensor.h>
#include <bq27441_fuel_gauge.h>
#include <bmi270_sensor.h>
#include <Wire.h>

BLEUart bleuart;
BLEDis bledis;

bno055_sensor bno;
bq27441_fuel_gauge fuel_gauge;
bmi270_sensor bmi(
  2,
  1000000,
  BMI2_ACC_ODR_400HZ,
  BMI2_GYR_ODR_200HZ
);

const String device_version = "v1.0";
const String device_name = "MotionWatch";
const String device_number = "3";

static volatile bool k_enable_bno055 = false;
static volatile bool k_enable_bmi270 = true;
static volatile bool k_print_bq27441 = false;
static volatile uint8_t k_batch_size = 16;
static volatile bool k_reset_binary_batch = false;
static const uint8_t k_sensor_mask_bno055 = 1 << 0;
static const uint8_t k_sensor_mask_bmi270 = 1 << 1;
static const uint8_t k_sensor_mask_bq27441 = 1 << 2;
static const uint8_t k_binary_packet_magic_a = 0xA5;
static const uint8_t k_binary_packet_magic_b = 0x5A;
static const uint8_t k_control_packet_magic_a = 0xA6;
static const uint8_t k_control_packet_magic_b = 0x6A;
static const uint32_t k_sample_interval_ms = 0;

static bool bno055_initialized = false;
static bool bmi270_initialized = false;
static bool bq27441_initialized = false;

static const uint8_t k_sensor_service_uuid_128[] = {
  0xA1, 0xDB, 0xD3, 0x6A, 0x00, 0xA6, 0xF7, 0x8C,
  0xE7, 0x11, 0x8F, 0x71, 0x1A, 0xFF, 0x67, 0xDF
};

static const uint8_t k_sensor_rssi_char_uuid_128[] = {
  0xA2, 0xDB, 0xD3, 0x6A, 0x00, 0xA6, 0xF7, 0x8C,
  0xE7, 0x11, 0x8F, 0x71, 0x1A, 0xFF, 0x67, 0xDF
};

BLEUuid sensor_service_uuid(k_sensor_service_uuid_128);
BLEUuid sensor_rssi_char_uuid(k_sensor_rssi_char_uuid_128);

BLEService sensor_service(sensor_service_uuid);
BLECharacteristic sensor_rssi_characteristic(sensor_rssi_char_uuid);

static int8_t current_rssi = -127;
static uint32_t last_rssi_update = 0;

uint32_t dropped_ble_tx = 0;
uint32_t dropped_ble_rx = 0;

#define ble_rx_buf_size (1024*16)
uint8_t ble_rx_buf[ble_rx_buf_size];
volatile uint32_t ble_rx_buf_idx = 0;

void append_u16(uint8_t* packet, uint16_t& offset, uint16_t value)
{
  packet[offset++] = static_cast<uint8_t>(value & 0xFF);
  packet[offset++] = static_cast<uint8_t>(value >> 8);
}

void append_i16(uint8_t* packet, uint16_t& offset, int16_t value)
{
  append_u16(packet, offset, static_cast<uint16_t>(value));
}

void append_u32(uint8_t* packet, uint16_t& offset, uint32_t value)
{
  append_u16(packet, offset, static_cast<uint16_t>(value & 0xFFFF));
  append_u16(packet, offset, static_cast<uint16_t>(value >> 16));
}

void process_ble_rx_control()
{
  while (ble_rx_buf_idx >= 4)
  {
    uint32_t packet_end = 0;
    for (; packet_end < ble_rx_buf_idx; ++packet_end)
    {
      if (ble_rx_buf[packet_end] == k_control_packet_magic_a &&
          packet_end + 1 < ble_rx_buf_idx &&
          ble_rx_buf[packet_end + 1] == k_control_packet_magic_b)
      {
        break;
      }
    }

    if (packet_end + 4 > ble_rx_buf_idx)
    {
      ble_rx_buf_idx = 0;
      return;
    }

    const uint8_t sensor_mask = ble_rx_buf[packet_end + 2];
    const uint8_t batch_size = ble_rx_buf[packet_end + 3];

    k_enable_bno055 = (sensor_mask & k_sensor_mask_bno055) != 0;
    k_enable_bmi270 = (sensor_mask & k_sensor_mask_bmi270) != 0;
    k_print_bq27441 = (sensor_mask & k_sensor_mask_bq27441) != 0;
    k_batch_size = batch_size >= 1 && batch_size <= 16
                     ? batch_size
                     : 16;
    k_reset_binary_batch = true;

    if (packet_end + 4 <= ble_rx_buf_idx)
    {
      ble_rx_buf_idx = 0;
    }
  }
}

bool i2c_device_present(uint8_t address)
{
  Wire.beginTransmission(address);
  return Wire.endTransmission() == 0;
}

void connect_callback(uint16_t conn_handle)
{
  BLEConnection* connection = Bluefruit.Connection(conn_handle);
  if (connection)
  {
    connection->monitorRssi(1);
  }
}

void disconnect_callback(uint16_t conn_handle, uint8_t reason)
{
  (void) conn_handle;
  (void) reason;

  current_rssi = -127;
  sensor_rssi_characteristic.write(&current_rssi, sizeof(current_rssi));
}

void rssi_changed_callback(uint16_t conn_hdl, int8_t rssi)
{
  (void) conn_hdl;

  current_rssi = rssi;
}

void ble_rx_cb(uint16_t)
{
  uint16_t len = bleuart.read(ble_rx_buf + ble_rx_buf_idx, sizeof(ble_rx_buf) - ble_rx_buf_idx);
  if (len > 0)
  {
    ble_rx_buf_idx += len;
    process_ble_rx_control();
    if (ble_rx_buf_idx >= sizeof(ble_rx_buf))
    {
      // Buffer overflow, drop data
      dropped_ble_rx += ble_rx_buf_idx;
      ble_rx_buf_idx = 0;
    }
  }
}

void setup_ble()
{
  Bluefruit.configPrphBandwidth(BANDWIDTH_MAX);
  Bluefruit.configCentralBandwidth(BANDWIDTH_MAX);
  Bluefruit.configUuid128Count(5);

  Bluefruit.begin();

  Bluefruit.setName((device_name + "-" + device_version + "-" + device_number).c_str());
  Bluefruit.setTxPower(8);

  Bluefruit.Periph.setConnectCallback(connect_callback);
  Bluefruit.Periph.setDisconnectCallback(disconnect_callback);
  Bluefruit.setRssiCallback(rssi_changed_callback);

  bledis.setManufacturer("VUT Brno");
  bledis.begin();

  // ===== Diagnostic service =====
  sensor_service.begin();

  sensor_rssi_characteristic.setProperties(CHR_PROPS_READ | CHR_PROPS_NOTIFY);

  sensor_rssi_characteristic.setPermission(SECMODE_OPEN, SECMODE_NO_ACCESS);

  sensor_rssi_characteristic.setFixedLen(sizeof(current_rssi));

  sensor_rssi_characteristic.setUserDescriptor("RSSI (dBm)");

  sensor_rssi_characteristic.begin();

  sensor_rssi_characteristic.write(
      &current_rssi,
      sizeof(current_rssi));

  // ===== BLE UART =====
  bleuart.begin();
  bleuart.bufferTXD(false);
  bleuart.setTimeout(20);
  bleuart.setRxCallback(ble_rx_cb);

  Bluefruit.Periph.setConnIntervalMS(7.5, 7.5);
  Bluefruit.configPrphConn(
      247,
      320,
      128,
      128);

  // ===== Advertising =====
  Bluefruit.Advertising.addFlags(
      BLE_GAP_ADV_FLAGS_LE_ONLY_GENERAL_DISC_MODE);

  Bluefruit.Advertising.addService(bleuart);
  Bluefruit.Advertising.addService(sensor_service);

  Bluefruit.ScanResponse.addName();

  Bluefruit.Advertising.setFastTimeout(0);
  Bluefruit.Advertising.start();
}

void setup() {
  Serial.begin(115200);
  Wire.setPins(4, 5);
  Wire.begin();
  Wire.setClock(100000);
  setup_ble();

  pinMode(1, OUTPUT);
  pinMode(6, OUTPUT);
  digitalWrite(1, HIGH);
  digitalWrite(6, HIGH);

  while (!(Bluefruit.connected() && bleuart.notifyEnabled()))
	{
		delay(100);
	}

  Serial.println("Starting");
  //bleuart.write("Connected\r\n");

  //if(k_enable_bmi270)
  {
    const int8_t bmi270_result = bmi.begin();
    if(!(bmi270_result == BMI2_OK))
    {
      delay(100);
      bleuart.println("Failed to initialize BMI270");
      bleuart.print("BMI270 error code: ");
      bleuart.println(bmi270_result);
      //bleuart.write("Failed to initialize BMI270\r\n");
    }
    else
    {
      delay(100);
      bmi270_initialized = true;
      bleuart.print("BMI270 initialized");
      //bleuart.write("BMI270 initialized\r\n");
    }
  }

  bleuart.print("I2C 0x28: ");
  bleuart.print(i2c_device_present(0x28) ? "found" : "missing");
  bleuart.print(", 0x55: ");
  bleuart.print(i2c_device_present(0x55) ? "found" : "missing");
  bleuart.print("\r\n");

  //if (k_enable_bno055)
  {
    bno055_initialized = bno.begin();
    if(!bno055_initialized)
    {
      delay(100);
      Serial.println("Failed to initialize BNO055");
      bleuart.write("Failed to initialize BNO055\r\n");
    }
    else
    {
      delay(100);
      Serial.println("BNO055 initialized");
      bleuart.write("BNO055 initialized\r\n");
    }
  }

  bq27441_initialized = fuel_gauge.begin();
  battery_status battery_status;
  if (bq27441_initialized && fuel_gauge.read_status(battery_status))
  {
    Serial.print("BQ27441 configured for ");
    Serial.print(battery_status.full_charge_capacity_mah);
    Serial.println(" mAh");
    bleuart.write("BQ27441 configured for 250 mAh\r\n");
  }
  else
  {
    Serial.println("Failed to initialize BQ27441");
    bleuart.write("Failed to initialize BQ27441\r\n");
  }
}

void loop() {
  // Update RSSI every second if connected
  if (Bluefruit.connected() && (millis() - last_rssi_update > 1000))
  {
    last_rssi_update = millis();

    BLEConnection* conn = Bluefruit.Connection(0);

    if (conn)
    {
      sensor_rssi_characteristic.write(&current_rssi, sizeof(current_rssi));
      sensor_rssi_characteristic.notify(&current_rssi, sizeof(current_rssi));
    }
  }

  static uint32_t last_sample_time = 0;
  static uint16_t batch_sequence = 0;
  static uint8_t batch_count = 0;
  static int16_t bno_batch_x[16];
  static int16_t bno_batch_y[16];
  static int16_t bno_batch_z[16];
  static int16_t bmi_batch_x[16];
  static int16_t bmi_batch_y[16];
  static int16_t bmi_batch_z[16];
  static uint8_t battery_batch_soc[16];
  static uint8_t packet[8 + 16 * 13];

  if (k_reset_binary_batch)
  {
    k_reset_binary_batch = false;
    batch_count = 0;
  }

  const uint32_t now = millis();
  if (now - last_sample_time >= k_sample_interval_ms)
  {
    last_sample_time = now;

    uint8_t sensor_mask = 0;
    bno055_data bno_data;
    bmi270_data bmi_data;
    battery_status battery_status;
    bool bno_available = false;
    bool bmi_available = false;
    bool battery_available = false;

    if (k_enable_bno055 && bno055_initialized)
    {
      sensor_mask |= k_sensor_mask_bno055;
      bno_available = bno.read_data(bno_data);
    }
    if (k_enable_bmi270 && bmi270_initialized)
    {
      sensor_mask |= k_sensor_mask_bmi270;
      bmi_available = bmi.read_data(bmi_data);
    }
    if (k_print_bq27441 && bq27441_initialized)
    {
      sensor_mask |= k_sensor_mask_bq27441;
      battery_available = fuel_gauge.read_status(battery_status);
    }

    bno_batch_x[batch_count] = bno_available
                                   ? static_cast<int16_t>(bno_data.orientation_x * 10)
                                   : 0x7FFF;
    bno_batch_y[batch_count] = bno_available
                                   ? static_cast<int16_t>(bno_data.orientation_y * 10)
                                   : 0x7FFF;
    bno_batch_z[batch_count] = bno_available
                                   ? static_cast<int16_t>(bno_data.orientation_z * 10)
                                   : 0x7FFF;
    bmi_batch_x[batch_count] = bmi_available
                                   ? static_cast<int16_t>(bmi_data.acceleration_x * 1000)
                                   : 0x7FFF;
    bmi_batch_y[batch_count] = bmi_available
                                   ? static_cast<int16_t>(bmi_data.acceleration_y * 1000)
                                   : 0x7FFF;
    bmi_batch_z[batch_count] = bmi_available
                                   ? static_cast<int16_t>(bmi_data.acceleration_z * 1000)
                                   : 0x7FFF;
    battery_batch_soc[batch_count] = battery_available
                                         ? static_cast<uint8_t>(battery_status.state_of_charge)
                                         : 0xFF;

    ++batch_count;

    if (batch_count == k_batch_size)
    {
      packet[0] = k_binary_packet_magic_a;
      packet[1] = k_binary_packet_magic_b;
      packet[2] = sensor_mask;
      packet[3] = batch_count;

      uint16_t offset = 4;
      append_u16(packet, offset, batch_sequence++);
      append_u32(packet, offset, now);

      for (uint8_t i = 0; i < batch_count; ++i)
      {
        if (sensor_mask & k_sensor_mask_bno055)
        {
          append_i16(packet, offset, bno_batch_x[i]);
          append_i16(packet, offset, bno_batch_y[i]);
          append_i16(packet, offset, bno_batch_z[i]);
        }
        if (sensor_mask & k_sensor_mask_bmi270)
        {
          append_i16(packet, offset, bmi_batch_x[i]);
          append_i16(packet, offset, bmi_batch_y[i]);
          append_i16(packet, offset, bmi_batch_z[i]);
        }
        if (sensor_mask & k_sensor_mask_bq27441)
        {
          packet[offset++] = battery_batch_soc[i];
        }
      }

      bleuart.write(packet, offset);
      batch_count = 0;
    }
  }
}
