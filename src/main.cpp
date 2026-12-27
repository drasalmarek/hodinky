
#include <Arduino.h>
#include <bluefruit.h>
#include <bno055_sensor.h>
#include <bq27441_fuel_gauge.h>
#include <bmi270_sensor.h>
#include <Wire.h>
#include <FreeRTOS.h>
#include <task.h>

BLEUart bleuart;
BLEDis bledis;
BLEBas blebas;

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
#ifndef DEVICE_NUMBER
#define DEVICE_NUMBER "3"
#endif
const String device_number = DEVICE_NUMBER;

static volatile bool k_enable_bno055 = false;
// Sensor selection must come from the controller. Do not silently fall back
// to BMI270 if the BLE mask has not arrived.
static volatile bool k_enable_bmi270 = false;
static const uint8_t k_batch_size = 1;
static volatile bool k_reset_binary_batch = false;
static const uint8_t k_sensor_mask_bno055 = 1 << 0;
static const uint8_t k_sensor_mask_bmi270 = 1 << 1;
static const uint8_t k_binary_packet_magic_a = 0xA5;
static const uint8_t k_binary_packet_magic_b = 0x5A;
static const uint8_t k_control_packet_magic_a = 0xA6;
static const uint8_t k_control_packet_magic_b = 0x6A;
// Keep a shared cadence all three boards sustain with the BNO055 and BMI270
// reads enabled together. The measured 8 ms target is 125 samples per second.
static const uint32_t k_sample_interval_ms = 8;
static const uint32_t k_bno_init_timeout_ms = 3500;

static volatile bool bno055_initialized = false;
static bool bmi270_initialized = false;
static bool bq27441_initialized = false;
static volatile bool bno055_init_complete = false;
static bool bno055_init_pending = false;
static bool bno055_init_timed_out = false;
static bool bno055_init_requested = false;
static bool fuel_gauge_init_attempted = false;
static bool sensor_selection_received = false;
static bool usb_serial_control_active = false;
static uint32_t bno055_init_started_at = 0;
static TaskHandle_t bno055_init_task_handle = nullptr;
static const uint32_t k_fuel_gauge_timeout_ms = 3500;
static bool fuel_gauge_operation_pending = false;
static bool fuel_gauge_operation_is_init = false;
static volatile bool fuel_gauge_operation_complete = false;
static volatile bool fuel_gauge_operation_success = false;
static volatile uint8_t fuel_gauge_operation_soc = 0;
static uint32_t fuel_gauge_operation_started_at = 0;
static uint32_t last_battery_update = 0;
static TaskHandle_t fuel_gauge_task_handle = nullptr;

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
static uint32_t ble_frames_attempted = 0;
static uint32_t ble_frames_sent = 0;
static uint32_t ble_frames_rejected = 0;
static uint32_t ble_frames_without_link = 0;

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

    // Ask the central for the settings used by the Bluefruit throughput example.
    // The central may keep more conservative settings; the loop reports what was
    // actually negotiated.
    const bool phy_requested = connection->requestPHY();
    const bool data_length_requested = connection->requestDataLengthUpdate();
    const bool mtu_requested = connection->requestMtuExchange(247);
    const bool interval_requested = connection->requestConnectionParameter(6, 0);
    Serial.print("BLE link setup requests: PHY=");
    Serial.print(phy_requested ? "ok" : "failed");
    Serial.print(" DLE=");
    Serial.print(data_length_requested ? "ok" : "failed");
    Serial.print(" MTU=");
    Serial.print(mtu_requested ? "ok" : "failed");
    Serial.print(" interval_7.5ms=");
    Serial.println(interval_requested ? "ok" : "failed");
  }
}

void disconnect_callback(uint16_t conn_handle, uint8_t reason)
{
  (void) conn_handle;
  (void) reason;

  // Never keep sampling the previous selection while waiting for the next
  // controller to reconnect and send its mask.
  k_enable_bno055 = false;
  k_enable_bmi270 = false;
  current_rssi = -127;
  sensor_rssi_characteristic.write(&current_rssi, sizeof(current_rssi));
}

void rssi_changed_callback(uint16_t conn_hdl, int8_t rssi)
{
  (void) conn_hdl;

  current_rssi = rssi;
}

void bno055_init_task(void*)
{
  bno055_initialized = bno.begin();
  bno055_init_complete = true;
  // Keep the handle valid until the main loop consumes the result or times out.
  vTaskSuspend(nullptr);
}

void fuel_gauge_task(void*)
{
  bool success = !fuel_gauge_operation_is_init || fuel_gauge.begin();
  battery_status status{};
  if (success)
  {
    success = fuel_gauge.read_status(status);
  }
  fuel_gauge_operation_success = success;
  if (success)
  {
    fuel_gauge_operation_soc = static_cast<uint8_t>(
        status.state_of_charge > 100 ? 100 : status.state_of_charge);
  }
  fuel_gauge_operation_complete = true;
  // The main loop consumes the result, updates BLE BAS, then deletes this task.
  vTaskSuspend(nullptr);
}

void start_bno055_initialization();

void start_fuel_gauge_operation(bool initialize, uint32_t time)
{
  fuel_gauge_operation_is_init = initialize;
  fuel_gauge_operation_complete = false;
  fuel_gauge_operation_success = false;
  fuel_gauge_operation_started_at = time;
  fuel_gauge_operation_pending = true;
  if (xTaskCreate(
          fuel_gauge_task,
          "fuel_gauge",
          768,
          nullptr,
          tskIDLE_PRIORITY + 1,
          &fuel_gauge_task_handle) != pdPASS)
  {
    fuel_gauge_operation_pending = false;
    fuel_gauge_task_handle = nullptr;
    Serial.println("Could not start BQ27441 task");
    bleuart.write("Could not start BQ27441 task\r\n");
  }
}

void service_sensor_initialization(uint32_t time)
{
  if (bno055_init_pending)
  {
    if (bno055_init_complete)
    {
      bno055_init_pending = false;
      if (bno055_init_task_handle)
      {
        vTaskDelete(bno055_init_task_handle);
        bno055_init_task_handle = nullptr;
      }
      Serial.print("BNO055 initialization result: ");
      Serial.println(bno055_initialized ? "ok" : "failed");
      if (!bno055_initialized)
      {
        bleuart.write("Failed to initialize BNO055\r\n");
      }
      else
      {
        bleuart.write("BNO055 initialized\r\n");
      }
    }
    else if (time - bno055_init_started_at >= k_bno_init_timeout_ms)
    {
      // Some I2C failures in the nRF52 Wire driver can wait indefinitely.
      // Stop the BNO task and let the independent SPI/BLE data path continue.
      bno055_init_pending = false;
      bno055_init_timed_out = true;
      bno055_initialized = false;
      if (bno055_init_task_handle)
      {
        vTaskDelete(bno055_init_task_handle);
        bno055_init_task_handle = nullptr;
      }
      Serial.println("BNO055 initialization timed out; disabling BNO055");
      bleuart.write("BNO055 initialization timed out\r\n");
    }
  }

  if (bno055_init_requested && k_enable_bno055 && !bno055_initialized &&
      !bno055_init_pending && !fuel_gauge_operation_pending)
  {
    bno055_init_requested = false;
    start_bno055_initialization();
  }

  if (fuel_gauge_operation_pending)
  {
    if (fuel_gauge_operation_complete)
    {
      fuel_gauge_operation_pending = false;
      if (fuel_gauge_task_handle)
      {
        vTaskDelete(fuel_gauge_task_handle);
        fuel_gauge_task_handle = nullptr;
      }

      if (fuel_gauge_operation_is_init)
      {
        bq27441_initialized = fuel_gauge_operation_success;
        Serial.print("BQ27441 initialization result: ");
        Serial.println(bq27441_initialized ? "ok" : "failed");
        if (bq27441_initialized)
        {
          Serial.println("BQ27441 configured for 250 mAh");
          bleuart.write("BQ27441 configured for 250 mAh\r\n");
        }
        else
        {
          bleuart.write("Failed to initialize BQ27441\r\n");
        }
      }

      if (fuel_gauge_operation_success)
      {
        blebas.write(fuel_gauge_operation_soc);
      }
      last_battery_update = time;
    }
    else if (time - fuel_gauge_operation_started_at >= k_fuel_gauge_timeout_ms)
    {
      fuel_gauge_operation_pending = false;
      if (fuel_gauge_task_handle)
      {
        vTaskDelete(fuel_gauge_task_handle);
        fuel_gauge_task_handle = nullptr;
      }
      if (fuel_gauge_operation_is_init)
      {
        bq27441_initialized = false;
        Serial.println("BQ27441 initialization timed out");
        bleuart.write("BQ27441 initialization timed out\r\n");
      }
      else
      {
        Serial.println("BQ27441 read timed out");
      }
      last_battery_update = time;
    }
  }

  if (sensor_selection_received && !usb_serial_control_active && !bno055_init_pending &&
      !fuel_gauge_init_attempted && !fuel_gauge_operation_pending)
  {
    fuel_gauge_init_attempted = true;
    if (bno055_init_timed_out)
    {
      Serial.println("Skipping BQ27441 because the shared I2C bus timed out");
    }
    else
    {
      Serial.println("BQ27441 initialization started");
      start_fuel_gauge_operation(true, time);
    }
  }

  if (bq27441_initialized && !fuel_gauge_operation_pending &&
      time - last_battery_update >= 2000)
  {
    start_fuel_gauge_operation(false, time);
  }
}

void start_bno055_initialization()
{
  if (!k_enable_bno055 || bno055_initialized || bno055_init_pending ||
      fuel_gauge_operation_pending)
  {
    return;
  }

  bno055_init_complete = false;
  bno055_init_timed_out = false;
  bno055_init_started_at = millis();
  if (xTaskCreate(
          bno055_init_task,
          "bno055_init",
          512,
          nullptr,
          tskIDLE_PRIORITY + 1,
          &bno055_init_task_handle) == pdPASS)
  {
    bno055_init_pending = true;
    Serial.println("BNO055 initialization started");
  }
  else
  {
    bno055_init_complete = true;
    Serial.println("Could not start BNO055 initialization task");
    bleuart.write("Could not start BNO055 initialization\r\n");
  }
}

template <typename Input, typename Reply>
void process_sensor_selection(Input& input, Reply& reply)
{
  while (input.available())
  {
    const int received = input.read();

    if (received == 'S' || received == 's')
    {
      // Stop producing samples but keep the BLE link alive. A later sensor
      // mask command ('1'..'3') starts measurement again.
      k_enable_bno055 = false;
      k_enable_bmi270 = false;
      sensor_selection_received = false;
      bno055_init_requested = false;
      bno055_initialized = false;
      bmi270_initialized = false;
      bno055_init_complete = false;

      if (bno055_init_pending)
      {
        bno055_init_pending = false;
        if (bno055_init_task_handle)
        {
          vTaskDelete(bno055_init_task_handle);
          bno055_init_task_handle = nullptr;
        }
      }

      Serial.println("Measurement stopped; waiting for sensor selection");
      reply.write("Measurement stopped; waiting for sensor selection\r\n");
      continue;
    }

    if (received < '1' || received > '3')
    {
      reply.write("Send S to stop, or a sensor mask between 1 and 3\r\n");
      continue;
    }

    const uint8_t sensor_mask = static_cast<uint8_t>(received - '0');
    const bool enable_bno = (sensor_mask & k_sensor_mask_bno055) != 0;
    const bool enable_bmi = (sensor_mask & k_sensor_mask_bmi270) != 0;
    sensor_selection_received = true;
    k_enable_bno055 = enable_bno;
    k_enable_bmi270 = enable_bmi;

    if (!enable_bno && bno055_init_pending)
    {
      bno055_init_requested = false;
      bno055_init_pending = false;
      bno055_init_complete = false;
      if (bno055_init_task_handle)
      {
        vTaskDelete(bno055_init_task_handle);
        bno055_init_task_handle = nullptr;
      }
      Serial.println("BNO055 initialization cancelled (sensor disabled)");
    }
    else if (!enable_bno)
    {
      bno055_init_requested = false;
    }

    if (enable_bno && !bno055_initialized)
    {
      bno055_init_requested = true;
    }

    if (enable_bmi && !bmi270_initialized)
    {
      Serial.println("BMI270 initialization started");
      const int8_t result = bmi.begin();
      Serial.print("BMI270 initialization result: ");
      Serial.println(result);
      if (result == BMI2_OK)
      {
        bmi270_initialized = true;
      }
      else
      {
        bleuart.print("Failed to initialize BMI270\r\nBMI270 error code: ");
        bleuart.println(result);
      }
    }

    Serial.print("Sensor selection applied: BNO055=");
    Serial.print(enable_bno ? "on" : "off");
    Serial.print(" BMI270=");
    Serial.println(enable_bmi ? "on" : "off");

    reply.write(enable_bno ? "BNO055 enabled\r\n" : "BNO055 disabled\r\n");
    reply.write(enable_bmi ? "BMI270 enabled\r\n" : "BMI270 disabled\r\n");
  }
}

void setup_ble()
{
  // Keep the 247-byte ATT MTU, but limit each connection event so that two
  // active wearables can share radio time. Queue 8 notifications to absorb
  // short scheduling delays without silently losing frames.
  Bluefruit.configPrphConn(247, 6, 8, 1);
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

  blebas.begin();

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

  Bluefruit.Periph.setConnIntervalMS(7.5, 7.5);

  // ===== Advertising =====
  Bluefruit.Advertising.addFlags(
      BLE_GAP_ADV_FLAGS_LE_ONLY_GENERAL_DISC_MODE);

  Bluefruit.Advertising.addService(bleuart);
  Bluefruit.Advertising.addService(sensor_service);
  Bluefruit.Advertising.addService(blebas);

  Bluefruit.ScanResponse.addName();

  Bluefruit.Advertising.setFastTimeout(0);
  Bluefruit.Advertising.start();
}

void setup() {
  Serial.begin(115200);
  Wire.setPins(4, 5);
  Wire.begin();
  Wire.setClock(400000);
  setup_ble();

  pinMode(1, OUTPUT);
  pinMode(6, OUTPUT);
  digitalWrite(1, HIGH);
  digitalWrite(6, HIGH);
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

  const uint32_t time = millis();
  if (Serial.available())
  {
    usb_serial_control_active = true;
  }
  process_sensor_selection(bleuart, bleuart);
  process_sensor_selection(Serial, Serial);
  static uint32_t last_ble_stats_time = 0;
  static uint32_t last_ble_frames_attempted = 0;
  static uint32_t last_ble_frames_sent = 0;
  static uint32_t last_ble_frames_rejected = 0;
  static uint32_t last_ble_frames_without_link = 0;

  if (time - last_ble_stats_time >= 1000)
  {
    const uint32_t elapsed_ms = time - last_ble_stats_time;
    last_ble_stats_time = time;

    BLEConnection* connection = Bluefruit.Connection(0);
    if (Serial)
    {
      Serial.print("BLE TX frames/s: attempted=");
      Serial.print((ble_frames_attempted - last_ble_frames_attempted) * 1000UL / elapsed_ms);
      Serial.print(" sent=");
      Serial.print((ble_frames_sent - last_ble_frames_sent) * 1000UL / elapsed_ms);
      Serial.print(" rejected=");
      Serial.print((ble_frames_rejected - last_ble_frames_rejected) * 1000UL / elapsed_ms);
      Serial.print(" no_link=");
      Serial.print((ble_frames_without_link - last_ble_frames_without_link) * 1000UL / elapsed_ms);
      if (connection)
      {
        Serial.print(" interval_ms=");
        Serial.print(connection->getConnectionInterval() * 1.25f, 2);
        Serial.print(" mtu=");
        Serial.print(connection->getMtu());
        Serial.print(" data_len=");
        Serial.print(connection->getDataLength());
        Serial.print(" phy=");
        Serial.print(connection->getPHY());
      }
      Serial.println();
    }

    last_ble_frames_attempted = ble_frames_attempted;
    last_ble_frames_sent = ble_frames_sent;
    last_ble_frames_rejected = ble_frames_rejected;
    last_ble_frames_without_link = ble_frames_without_link;
  }

  service_sensor_initialization(time);
  if (fuel_gauge_operation_pending || bno055_init_pending)
  {
    return;
  }

  static uint32_t last_sample_time = 0;
  static int16_t bno_batch_x;
  static int16_t bno_batch_y;
  static int16_t bno_batch_z;
  static int16_t bmi_batch_x;
  static int16_t bmi_batch_y;
  static int16_t bmi_batch_z;
  static uint8_t packet[8 + 12];
  static uint8_t usb_packet[19];

  if (time - last_sample_time >= k_sample_interval_ms)
  {
    last_sample_time = time;

    uint8_t sensor_mask = 0;
    bno055_data bno_data;
    bmi270_data bmi_data;
    bool bno_available = false;
    bool bmi_available = false;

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

    // Do not emit empty frames while no requested sensor is initialized.
    if (sensor_mask == 0)
    {
      return;
    }

    bno_batch_x = bno_available
                                   ? static_cast<int16_t>(bno_data.orientation_x * 10)
                                   : 0x7FFF;
    bno_batch_y = bno_available
                                   ? static_cast<int16_t>(bno_data.orientation_y * 10)
                                   : 0x7FFF;
    bno_batch_z = bno_available
                                   ? static_cast<int16_t>(bno_data.orientation_z * 10)
                                   : 0x7FFF;
    bmi_batch_x = bmi_available
                                   ? static_cast<int16_t>(bmi_data.acceleration_x * 1000)
                                   : 0x7FFF;
    bmi_batch_y = bmi_available
                                   ? static_cast<int16_t>(bmi_data.acceleration_y * 1000)
                                   : 0x7FFF;
    bmi_batch_z = bmi_available
                                   ? static_cast<int16_t>(bmi_data.acceleration_z * 1000)
                                   : 0x7FFF;

    packet[0] = k_binary_packet_magic_a;
    packet[1] = k_binary_packet_magic_b;
    packet[2] = sensor_mask;

    uint16_t offset = 3;
    append_u32(packet, offset, time);

    if (sensor_mask & k_sensor_mask_bno055)
    {
      append_i16(packet, offset, bno_batch_x);
      append_i16(packet, offset, bno_batch_y);
      append_i16(packet, offset, bno_batch_z);
    }
    if (sensor_mask & k_sensor_mask_bmi270)
    {
      append_i16(packet, offset, bmi_batch_x);
      append_i16(packet, offset, bmi_batch_y);
      append_i16(packet, offset, bmi_batch_z);
    }

    usb_packet[0] = k_binary_packet_magic_a;
    usb_packet[1] = k_binary_packet_magic_b;
    usb_packet[2] = sensor_mask;
    uint16_t usb_offset = 3;
    append_u32(usb_packet, usb_offset, time);
    append_i16(usb_packet, usb_offset, bno_batch_x);
    append_i16(usb_packet, usb_offset, bno_batch_y);
    append_i16(usb_packet, usb_offset, bno_batch_z);
    append_i16(usb_packet, usb_offset, bmi_batch_x);
    append_i16(usb_packet, usb_offset, bmi_batch_y);
    append_i16(usb_packet, usb_offset, bmi_batch_z);

    if (Bluefruit.connected() && bleuart.notifyEnabled())
    {
      ++ble_frames_attempted;
      if (bleuart.write(packet, offset) == offset)
      {
        ++ble_frames_sent;
      }
      else
      {
        ++ble_frames_rejected;
        ++dropped_ble_tx;
      }
    }
    else
    {
      ++ble_frames_without_link;
    }

    // USB CDC uses the same framed binary protocol as BLE. The host can
    // resynchronize on A5 5A after reconnects or a partial frame.
    if (Serial && Serial.availableForWrite() >= usb_offset)
    {
      Serial.write(usb_packet, usb_offset);
    }
  }
}
