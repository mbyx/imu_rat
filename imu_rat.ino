#include <Arduino.h>
#include <WiFi.h>
#include <WebServer.h>
#include <WiFiManager.h>
#include <ElegantOTA.h>
#include <Wire.h>
#include <BLEDevice.h>
#include <BLEUtils.h>
#include <BLEServer.h>
#include <BLEHIDDevice.h>
#include <BLESecurity.h>
#include <Button.h>

enum class IMURatState
{
  WifiUpdate,
  BluetoothTransmit,
};

IMURatState current_state = IMURatState::BluetoothTransmit;

#define STATE_SWITCH_GPIO 0
Button state_switch_button(STATE_SWITCH_GPIO);

const uint8_t hidReportDescriptor[] = {
    0x05, 0x01, // Usage Page (Generic Desktop)
    0x09, 0x02, // Usage (Mouse)
    0xA1, 0x01, // Collection (Application)
    0x09, 0x01, //   Usage (Pointer)
    0xA1, 0x00, //   Collection (Physical)
    0x85, 0x01, //     Report ID (1)
    0x05, 0x09, //     Usage Page (Button)
    0x19, 0x01, //     Usage Minimum (Button 1)
    0x29, 0x03, //     Usage Maximum (Button 3)
    0x15, 0x00, //     Logical Minimum (0)
    0x25, 0x01, //     Logical Maximum (1)
    0x75, 0x01, //     Report Size (1)
    0x95, 0x03, //     Report Count (3)
    0x81, 0x02, //     Input (Data, Variable, Absolute)
    0x75, 0x05, //     Report Size (5)
    0x95, 0x01, //     Report Count (1)
    0x81, 0x03, //     Input (Constant, Variable, Absolute)
    0x05, 0x01, //     Usage Page (Generic Desktop)
    0x09, 0x30, //     Usage (X)
    0x09, 0x31, //     Usage (Y)
    0x15, 0x81, //     Logical Minimum (-127)
    0x25, 0x7F, //     Logical Maximum (127)
    0x75, 0x08, //     Report Size (8)
    0x95, 0x02, //     Report Count (2)
    0x81, 0x06, //     Input (Data, Variable, Relative)
    0xC0,       //   End Collection
    0xC0        // End Collection
};

struct MouseReport
{
  uint8_t buttons;
  int8_t x;
  int8_t y;
} __attribute__((packed));

class MPU6500 {
private:
  const uint8_t _addr = 0x68;
  const uint8_t REG_CONFIG        = 0x1A;
  const uint8_t REG_GYRO_CONFIG   = 0x1B;
  const uint8_t REG_ACCEL_CONFIG  = 0x1C;
  const uint8_t REG_PWR_MGMT_1    = 0x6B;
  const uint8_t REG_DATA_START    = 0x3B;

  const float ACCEL_SCALE = 16384.0;
  const float GYRO_SCALE  = 131.0;

  int16_t ax_offset = 0, ay_offset = 0, az_offset = 0;
  int16_t gx_offset = 0, gy_offset = 0, gz_offset = 0;

  void writeReg(uint8_t reg, uint8_t value) {
    Wire.beginTransmission(_addr);
    Wire.write(reg);
    Wire.write(value);
    Wire.endTransmission();
  }

public:
  struct Data {
    float ax, ay, az;
    float temp;
    float gx, gy, gz;
  };

  MPU6500() {}

  bool begin(int sda = 21, int scl = 22) {
    Wire.begin(sda, scl);
    Wire.setClock(400000);
    writeReg(REG_PWR_MGMT_1, 0x00);
    delay(10);
    writeReg(REG_GYRO_CONFIG, 0x08);
    writeReg(REG_ACCEL_CONFIG, 0x00);
    writeReg(REG_CONFIG, 0x04);
    return true;
  }

  void calibrate(int numSamples = 600) {
    long ax_sum = 0, ay_sum = 0, az_sum = 0;
    long gx_sum = 0, gy_sum = 0, gz_sum = 0;
    
    delay(150); 
    
    for (int i = 0; i < numSamples; i++) {
      Wire.beginTransmission(_addr);
      Wire.write(REG_DATA_START);
      Wire.endTransmission(false);
      Wire.requestFrom(_addr, (uint8_t)14);
      if (Wire.available() == 14) {
        ax_sum += (int16_t)((Wire.read() << 8) | Wire.read());
        ay_sum += (int16_t)((Wire.read() << 8) | Wire.read());
        az_sum += (int16_t)((Wire.read() << 8) | Wire.read());
        Wire.read(); Wire.read();
        gx_sum += (int16_t)((Wire.read() << 8) | Wire.read());
        gy_sum += (int16_t)((Wire.read() << 8) | Wire.read());
        gz_sum += (int16_t)((Wire.read() << 8) | Wire.read());
      }
      delay(1);
    }
    ax_offset = ax_sum / numSamples;
    ay_offset = ay_sum / numSamples;
    az_offset = (az_sum / numSamples) - 16384;
    gx_offset = gx_sum / numSamples;
    gy_offset = gy_sum / numSamples;
    gz_offset = gz_sum / numSamples;
  }

  Data readData() {
    Data sensorValues = {0};
    Wire.beginTransmission(_addr);
    Wire.write(REG_DATA_START);
    Wire.endTransmission(false);
    Wire.requestFrom(_addr, (uint8_t)14);
    if (Wire.available() == 14) {
      int16_t raw_ax = (int16_t)((Wire.read() << 8) | Wire.read()) - ax_offset;
      int16_t raw_ay = (int16_t)((Wire.read() << 8) | Wire.read()) - ay_offset;
      int16_t raw_az = (int16_t)((Wire.read() << 8) | Wire.read()) - az_offset;
      int16_t raw_temp = (int16_t)((Wire.read() << 8) | Wire.read());
      int16_t raw_gx = (int16_t)((Wire.read() << 8) | Wire.read()) - gx_offset;
      int16_t raw_gy = (int16_t)((Wire.read() << 8) | Wire.read()) - gy_offset;
      int16_t raw_gz = (int16_t)((Wire.read() << 8) | Wire.read()) - gz_offset;

      sensorValues.ax = (float)raw_ax / ACCEL_SCALE;
      sensorValues.ay = (float)raw_ay / ACCEL_SCALE;
      sensorValues.az = (float)raw_az / ACCEL_SCALE;
      sensorValues.gx = (float)raw_gx / 65.5; 
      sensorValues.gy = (float)raw_gy / 65.5; 
      sensorValues.gz = (float)raw_gz / 65.5; 
      sensorValues.temp = ((float)raw_temp / 340.0) + 36.53;
    }
    return sensorValues;
  }
};

class UpdateManager
{
private:
  WebServer *_server;
  WiFiManager *_wm;

public:
  UpdateManager()
  {
    _server = nullptr;
    _wm = nullptr;
  }

  void begin()
  {
    _wm = new WiFiManager();
    _server = new WebServer(80);
    if (!_wm->autoConnect("AutoConnectAP"))
    {
      delay(3000);
      ESP.restart();
    }
    _server->on("/", [this]()
                { _server->send(200, "text/plain", "OTA Mode Active. Navigate to /update"); });
    ElegantOTA.begin(_server);
    _server->begin();
  }

  void handle()
  {
    if (_server != nullptr)
    {
      _server->handleClient();
      ElegantOTA.loop();
    }
  }

  void stop()
  {
    if (_server != nullptr)
    {
      _server->stop();
      delete _server;
      _server = nullptr;
    }
    if (_wm != nullptr)
    {
      delete _wm;
      _wm = nullptr;
    }
    WiFi.disconnect(true, true);
    WiFi.mode(WIFI_OFF);
  }
};

class BLEMouseManager : public BLEServerCallbacks, public BLESecurityCallbacks
{
private:
  BLEHIDDevice *hid;
  BLEServer *server;

public:
  BLECharacteristic *inputMouse;
  bool deviceConnected = false;

  void onConnect(BLEServer *pServer) { deviceConnected = true; }
  void onDisconnect(BLEServer *pServer) {
    deviceConnected = false;
    BLEDevice::startAdvertising();
  }
  bool onSecurityRequest() { return true; }
  void onAuthenticationComplete(esp_ble_auth_cmpl_t auth_cmpl) {}
  uint32_t onPassKeyRequest() { return 0; }
  void onPassKeyNotify(uint32_t pass_key) {}
  bool onConfirmPIN(uint32_t pass_key) { return true; }

  void begin()
  {
    BLEDevice::init("ESP32-IMU-Mouse");
    BLESecurity *pSecurity = new BLESecurity();
    pSecurity->setAuthenticationMode(ESP_LE_AUTH_BOND);
    pSecurity->setCapability(ESP_IO_CAP_NONE);
    pSecurity->setInitEncryptionKey(ESP_BLE_ENC_KEY_MASK | ESP_BLE_ID_KEY_MASK);
    pSecurity->setRespEncryptionKey(ESP_BLE_ENC_KEY_MASK | ESP_BLE_ID_KEY_MASK);
    BLEDevice::setSecurityCallbacks(this);

    server = BLEDevice::createServer();
    server->setCallbacks(this);

    hid = new BLEHIDDevice(server);
    hid->manufacturer()->setValue("Custom");
    hid->pnp(0x02, 0x05ac, 0x820a, 0x0110);
    hid->hidInfo(0x00, 0x01);
    hid->reportMap((uint8_t *)hidReportDescriptor, sizeof(hidReportDescriptor));

    inputMouse = hid->inputReport(1);
    hid->setBatteryLevel(100);
    hid->startServices();

    BLEAdvertising *advertising = BLEDevice::getAdvertising();
    advertising->setAppearance(0x03C2);
    advertising->addServiceUUID(hid->hidService()->getUUID());
    advertising->setScanResponse(false);
    advertising->setMinPreferred(0x06);
    advertising->setMaxPreferred(0x12);
    BLEDevice::startAdvertising();
  }

  void stop()
  {
    BLEDevice::deinit(false);
    deviceConnected = false;
  }
};

MPU6500 imu;
UpdateManager wifiUpdater;
BLEMouseManager bleMouse;
unsigned long previousMillis = 0;

void changeState(IMURatState newState)
{
  if (newState == IMURatState::WifiUpdate)
  {
    Serial.println("Shutting down BLE, launching Wi-Fi...");
    bleMouse.stop();
    delay(200);
    wifiUpdater.begin();
    current_state = IMURatState::WifiUpdate;
  }
  else
  {
    Serial.println("Shutting down Wi-Fi, launching BLE...");
    wifiUpdater.stop();
    delay(200);
    bleMouse.begin();
    current_state = IMURatState::BluetoothTransmit;
  }
}

void setup()
{
  Serial.begin(115200);
  pinMode(STATE_SWITCH_GPIO, INPUT_PULLUP);
  state_switch_button.begin();

  bleMouse.begin();

  imu.begin(21, 22);
  imu.calibrate(500);
}

void loop()
{
  if (state_switch_button.pressed())
  {
    if (current_state == IMURatState::BluetoothTransmit)
    {
      changeState(IMURatState::WifiUpdate);
    }
    else
    {
      changeState(IMURatState::BluetoothTransmit);
    }
  }

  switch (current_state)
  {
  case IMURatState::BluetoothTransmit:
  {
    if (bleMouse.deviceConnected)
    {
      unsigned long currentMillis = millis();
      if (currentMillis - previousMillis >= 10)
      {
        previousMillis = currentMillis;

        MPU6500::Data data = imu.readData();

        MouseReport report;
        // Which gyro value to use depends heavily on orientation of sensor.
        report.x = (int8_t)constrain(data.gy * -0.5, -127, 127);
        report.y = (int8_t)constrain(data.gx * 0.5, -127, 127);
        report.buttons = 0;

        bleMouse.inputMouse->setValue((uint8_t *)&report, sizeof(report));
        bleMouse.inputMouse->notify();
      }
    }
    break;
  }

  case IMURatState::WifiUpdate:
  {
    wifiUpdater.handle();
    break;
  }
  }
}