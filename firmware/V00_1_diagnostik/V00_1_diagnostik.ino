/*
 * Turunan V00_1.ino untuk diagnosis CAN -> dua MCP4725.
 * Uji pertama dengan OUT kedua DAC terpisah dari kontrol motor.
 * Register DAC yang terbaca bukan pengukuran tegangan OUT/gerak roda.
 * Nano klasik: D10=CS, D11=MOSI, D12=MISO, D13=SCK; A4=SDA, A5=SCL.
 */
#include <Wire.h>
#include <Adafruit_MCP4725.h>
#include <mcp2515.h>

const uint32_t COMMAND_ID = 0x0CF11E00UL;
const uint32_t STATUS_ID = 0x18F11000UL;
const uint16_t NEUTRAL = 0x07FF;
const uint32_t COMMAND_TIMEOUT_MS = 500;
// Tetap mengikuti file dosen. Jangan menebak alamat dari warna board.
const uint8_t STEERING_ADDRESS = 0x60;
const uint8_t SPEED_ADDRESS = 0x61;

enum DacResult : uint8_t {
  DAC_OK = 0,
  DAC_NOT_FOUND = 1,
  DAC_WRITE_FAILED = 2,
  DAC_READ_FAILED = 3,
  DAC_READ_MISMATCH = 4
};

struct DacChannel {
  Adafruit_MCP4725 driver;
  uint8_t address;
  bool found;
  uint16_t observed;
  uint8_t powerDown;
  DacResult result;
};

DacChannel steering;
DacChannel speed;
MCP2515 mcp2515(10);
bool canReady = false;
bool dacFaultLatched = false;
bool commandTimedOut = true;
uint32_t lastCommandMs = 0;
uint32_t lastNeutralMs = 0;
uint32_t lastPrintMs = 0;
uint16_t previousSteering = NEUTRAL;
uint16_t previousSpeed = NEUTRAL;

bool readDac(DacChannel &channel) {
  Wire.clearWireTimeoutFlag();
  const uint8_t count = Wire.requestFrom(channel.address, (uint8_t)5);
  if (count != 5 || Wire.getWireTimeoutFlag()) {
    while (Wire.available()) Wire.read();
    channel.observed = 0xFFFF;  // Tidak ada hasil baca yang dapat dipercaya.
    channel.powerDown = 0xFF;
    return false;
  }
  const uint8_t status = Wire.read();
  const uint8_t high = Wire.read();
  const uint8_t low = Wire.read();
  Wire.read();  // EEPROM high: tidak diubah oleh sketch ini.
  Wire.read();  // EEPROM low.
  channel.observed = ((uint16_t)high << 4) | (low >> 4);
  channel.powerDown = (status >> 1) & 3;
  return true;
}

bool writeAndCheck(DacChannel &channel, uint16_t value) {
  if (!channel.found) {
    channel.result = DAC_NOT_FOUND;
    channel.observed = 0xFFFF;
    return false;
  }
  Wire.clearWireTimeoutFlag();
  const bool written = channel.driver.setVoltage(value, false, 100000);
  const bool writeTimeout = Wire.getWireTimeoutFlag();
  const bool readable = readDac(channel);
  if (!written || writeTimeout) channel.result = DAC_WRITE_FAILED;
  else if (!readable) channel.result = DAC_READ_FAILED;
  else if (channel.observed != value || channel.powerDown != 0)
    channel.result = DAC_READ_MISMATCH;
  else channel.result = DAC_OK;
  return channel.result == DAC_OK;
}

void setNeutral() {
  // Selalu mencoba kedua kanal; kegagalan kanal A tidak melewati kanal B.
  const bool a = writeAndCheck(steering, NEUTRAL);
  const bool b = writeAndCheck(speed, NEUTRAL);
  if (!a || !b) dacFaultLatched = true;
  lastNeutralMs = millis();
}

void sendStatus() {
  if (!canReady) return;
  can_frame frame = {};
  frame.can_id = STATUS_ID | CAN_EFF_FLAG;
  frame.can_dlc = 8;
  // Nilai register yang terbaca, bukan sekadar salinan permintaan.
  frame.data[0] = steering.observed & 0xFF;
  frame.data[1] = steering.observed >> 8;
  frame.data[2] = speed.observed & 0xFF;
  frame.data[3] = speed.observed >> 8;
  uint8_t fault = 0;
  if (steering.result != DAC_OK) fault |= 0x02;
  if (speed.result != DAC_OK) fault |= 0x04;
  if (dacFaultLatched) fault |= 0x08;
  frame.data[4] = commandTimedOut ? 0xFF : fault;
  frame.data[5] = steering.result;
  frame.data[6] = speed.result;
  frame.data[7] = 1;  // Versi laporan diagnosis.
  if (mcp2515.sendMessage(&frame) != MCP2515::ERROR_OK)
    Serial.println(F("CAN_STATUS_TX_FAILED"));
}

void printStatus(uint16_t requestedA, uint16_t requestedB) {
  Serial.print(F("REQ_A=0x")); Serial.print(requestedA, HEX);
  Serial.print(F(" REQ_B=0x")); Serial.print(requestedB, HEX);
  Serial.print(F(" READ_A=0x")); Serial.print(steering.observed, HEX);
  Serial.print(F(" READ_B=0x")); Serial.print(speed.observed, HEX);
  Serial.print(F(" RESULT_A=")); Serial.print((uint8_t)steering.result);
  Serial.print(F(" RESULT_B=")); Serial.print((uint8_t)speed.result);
  Serial.print(F(" LATCH=")); Serial.print(dacFaultLatched);
  Serial.print(F(" TIMEOUT=")); Serial.println(commandTimedOut);
  lastPrintMs = millis();
}

bool configureCan() {
  if (mcp2515.reset() != MCP2515::ERROR_OK) return false;
  // Kristal tetap 8 MHz seperti file dosen; cek tulisan kristal di modul.
  if (mcp2515.setBitrate(CAN_250KBPS, MCP_8MHZ) != MCP2515::ERROR_OK)
    return false;
  if (mcp2515.setFilterMask(MCP2515::MASK0, true, CAN_EFF_MASK)
      != MCP2515::ERROR_OK) return false;
  if (mcp2515.setFilterMask(MCP2515::MASK1, true, CAN_EFF_MASK)
      != MCP2515::ERROR_OK) return false;
  const MCP2515::RXF filters[] = {MCP2515::RXF0, MCP2515::RXF1,
    MCP2515::RXF2, MCP2515::RXF3, MCP2515::RXF4, MCP2515::RXF5};
  for (uint8_t i = 0; i < 6; ++i) {
    if (mcp2515.setFilter(filters[i], true, COMMAND_ID)
        != MCP2515::ERROR_OK) return false;
  }
  // Fungsi mask/filter library masuk configuration mode; normal harus terakhir.
  return mcp2515.setNormalMode() == MCP2515::ERROR_OK;
}

void scanAddresses() {
  Serial.println(F("I2C_SCAN 0x60..0x67 (alamat saja, tanpa tulis DAC)"));
  for (uint8_t address = 0x60; address <= 0x67; ++address) {
    Wire.clearWireTimeoutFlag();
    Wire.beginTransmission(address);
    const uint8_t result = Wire.endTransmission();
    Serial.print(F("ADDR=0x")); Serial.print(address, HEX);
    Serial.print(F(" ACK="));
    Serial.println(result == 0 && !Wire.getWireTimeoutFlag());
  }
}

void setup() {
  Serial.begin(115200);
  delay(100);
  Serial.println(F("eWheelChair V00_1_DIAGNOSTIK v1"));
  Wire.begin();
  Wire.setClock(100000);
  Wire.setWireTimeout(25000, true);
  scanAddresses();
  steering.address = STEERING_ADDRESS;
  speed.address = SPEED_ADDRESS;
  steering.found = steering.driver.begin(steering.address, &Wire);
  speed.found = speed.driver.begin(speed.address, &Wire);
  Wire.setClock(100000);
  Wire.setWireTimeout(25000, true);
  setNeutral();
  canReady = configureCan();
  if (!canReady) Serial.println(F("CAN_INIT_FAILED; hanya mencoba netral"));
  if (dacFaultLatched)
    Serial.println(F("DAC_FAULT; gerak ditolak sampai rangkaian diperiksa dan reset"));
  lastCommandMs = millis();
  printStatus(NEUTRAL, NEUTRAL);
  sendStatus();
}

void loop() {
  const uint32_t now = millis();
  if ((uint32_t)(now - lastCommandMs) >= COMMAND_TIMEOUT_MS) {
    const bool justExpired = !commandTimedOut;
    commandTimedOut = true;
    if (justExpired || (uint32_t)(now - lastNeutralMs) >= COMMAND_TIMEOUT_MS) {
      setNeutral();
      sendStatus();
    }
  }
  if (dacFaultLatched && !commandTimedOut &&
      (uint32_t)(now - lastNeutralMs) >= COMMAND_TIMEOUT_MS)
    setNeutral();
  if ((uint32_t)(now - lastPrintMs) >= 1000)
    printStatus(commandTimedOut ? NEUTRAL : previousSteering,
                commandTimedOut ? NEUTRAL : previousSpeed);
  if (!canReady) return;

  can_frame incoming = {};
  if (mcp2515.readMessage(&incoming) != MCP2515::ERROR_OK) return;
  if (!(incoming.can_id & CAN_EFF_FLAG) ||
      (incoming.can_id & (CAN_RTR_FLAG | CAN_ERR_FLAG)) ||
      (incoming.can_id & CAN_EFF_MASK) != COMMAND_ID ||
      incoming.can_dlc != 8) return;
  const uint16_t requestedA = (uint16_t)incoming.data[0] |
      ((uint16_t)incoming.data[1] << 8);
  const uint16_t requestedB = (uint16_t)incoming.data[2] |
      ((uint16_t)incoming.data[3] << 8);
  if (requestedA > 0x0FFF || requestedB > 0x0FFF) return;
  // Hanya frame valid yang menunda timeout.
  lastCommandMs = millis();
  commandTimedOut = false;
  if (dacFaultLatched) {
    setNeutral();
  } else {
    const bool a = writeAndCheck(steering, requestedA);
    const bool b = writeAndCheck(speed, requestedB);
    if (!a || !b) {
      // Cetak sebab sebelum usaha netral mengubah hasil transaksi terakhir.
      printStatus(requestedA, requestedB);
      dacFaultLatched = true;
      setNeutral();
    }
  }
  sendStatus();
  if (requestedA != previousSteering || requestedB != previousSpeed ||
      dacFaultLatched || (uint32_t)(millis() - lastPrintMs) >= 1000)
    printStatus(requestedA, requestedB);
  previousSteering = requestedA;
  previousSpeed = requestedB;
}
