// ================================================================
//  RFM69 BURST RECEIVER — with uplink command send
//  Non-blocking throughout.
// ================================================================

#include <RH_RF69.h>

// ----------------------------------------------------------------
//  Pins / radio config — must match transmitter
// ----------------------------------------------------------------
#define RF69_FREQ   434.0
#define RF69_CS      20
#define RF69_INT      3

uint8_t enc_key[] = {
  0x01, 0x02, 0x03, 0x04, 0x05, 0x06, 0x07, 0x08,
  0x01, 0x02, 0x03, 0x04, 0x05, 0x06, 0x07, 0x08
};

RH_RF69 rf69(RF69_CS, RF69_INT);

// ----------------------------------------------------------------
//  Timing
// ----------------------------------------------------------------
#define PACKET_TIMEOUT_MS  1000   // warn if a downlink type goes silent
#define CMD_INTERVAL_MS     200   // how often to send a command uplink

// ================================================================
//  DOWNLINK STRUCTS  (transmitter → receiver)
//  Must be byte-for-byte identical to the transmitter.
// ================================================================
#pragma pack(push, 1)

struct Packet1_t {
  float tlmAccX,  tlmAccY,  tlmAccZ;
  float tlmGyroX, tlmGyroY, tlmGyroZ;
  float tlmVelX,  tlmVelY,  tlmVelZ;
  float tlmOriX,  tlmOriY,  tlmOriZ;
  float tlmBaroAlt, tlmBaroPres, tlmBaroTem;
} radiopacket;

struct Packet2_t {
  float tlmPyro1, tlmPyro2;
  float tlmGNSSfix, tlmGNSSsats, tlmGNSSposUnc, tlmGNSSvelUnc;
  float tlmServXPos, tlmServXNeg, tlmServYPos, tlmServYNeg;
  float tlmServStatus;
  float tlmSig;
  float tlmVbat;
} radiopacket2;

struct Packet3_t {
  int16_t tlmLidarAlt;
  int32_t tlmState;
} radiopacket3;

// ================================================================
//  UPLINK STRUCT  (receiver → transmitter)
// ================================================================
struct CmdPacket_t {
  uint8_t cmdArm;
  uint8_t cmdAbort;
  float   cmdSetpoint;
} cmdPacket;

#pragma pack(pop)

// ================================================================
//  DOWNLINK DISPATCH TABLE
// ================================================================
static const uint8_t EXPECTED_SIZES[] = {
  sizeof(radiopacket),
  sizeof(radiopacket2),
  sizeof(radiopacket3),
};
static const uint8_t PKT_COUNT =
  sizeof(EXPECTED_SIZES) / sizeof(EXPECTED_SIZES[0]);

// ================================================================
//  PER-PACKET STATS
// ================================================================
struct PacketStats {
  uint32_t count;
  uint32_t lastMs;
  int16_t  lastRssi;
  bool     everReceived;
};
static PacketStats stats[8];   // size >= PKT_COUNT

// ================================================================
//  DOWNLINK DISPATCH & HANDLERS
// ================================================================
void rxDispatch(const uint8_t* buf, uint8_t len, int16_t rssi) {
  int8_t idx = -1;
  for (uint8_t i = 0; i < PKT_COUNT; i++) {
    if (len == EXPECTED_SIZES[i]) { idx = i; break; }
  }

  if (idx < 0) {
    Serial.print(F("WARN: unknown downlink size="));
    Serial.println(len);
    return;
  }

  stats[idx].count++;
  stats[idx].lastMs       = millis();
  stats[idx].lastRssi     = rssi;
  stats[idx].everReceived = true;

  switch (idx) {
    case 0: memcpy(&radiopacket,  buf, len); onPacket1(); break;
    case 1: memcpy(&radiopacket2, buf, len); onPacket2(); break;
    case 2: memcpy(&radiopacket3, buf, len); onPacket3(); break;
    // case 3: memcpy(&radiopacket4, buf, len); onPacket4(); break;
  }
}

void onPacket1() {
  Serial.print(F("[PKT1]"));
  Serial.print(F(" Acc="));
  Serial.print(radiopacket.tlmAccX, 2);  Serial.print(F(","));
  Serial.print(radiopacket.tlmAccY, 2);  Serial.print(F(","));
  Serial.print(radiopacket.tlmAccZ, 2);
  Serial.print(F(" Gyro="));
  Serial.print(radiopacket.tlmGyroX, 2); Serial.print(F(","));
  Serial.print(radiopacket.tlmGyroY, 2); Serial.print(F(","));
  Serial.print(radiopacket.tlmGyroZ, 2);
  Serial.print(F(" Vel="));
  Serial.print(radiopacket.tlmVelX, 2);  Serial.print(F(","));
  Serial.print(radiopacket.tlmVelY, 2);  Serial.print(F(","));
  Serial.print(radiopacket.tlmVelZ, 2);
  Serial.print(F(" Ori="));
  Serial.print(radiopacket.tlmOriX, 2);  Serial.print(F(","));
  Serial.print(radiopacket.tlmOriY, 2);  Serial.print(F(","));
  Serial.print(radiopacket.tlmOriZ, 2);
  Serial.print(F(" Alt="));   Serial.print(radiopacket.tlmBaroAlt,  1);
  Serial.print(F(" Pres="));  Serial.print(radiopacket.tlmBaroPres, 1);
  Serial.print(F(" Temp="));  Serial.print(radiopacket.tlmBaroTem,  1);
  Serial.print(F(" RSSI="));  Serial.print(stats[0].lastRssi);
  Serial.println(F(" dBm"));
}

void onPacket2() {
  Serial.print(F("[PKT2]"));
  Serial.print(F(" Pyro="));
  Serial.print(radiopacket2.tlmPyro1, 0); Serial.print(F(","));
  Serial.print(radiopacket2.tlmPyro2, 0);
  Serial.print(F(" GNSS fix="));
  Serial.print(radiopacket2.tlmGNSSfix,    0);
  Serial.print(F(" sats="));
  Serial.print(radiopacket2.tlmGNSSsats,   0);
  Serial.print(F(" posUnc="));
  Serial.print(radiopacket2.tlmGNSSposUnc, 2);
  Serial.print(F(" velUnc="));
  Serial.print(radiopacket2.tlmGNSSvelUnc, 2);
  Serial.print(F(" Serv="));
  Serial.print(radiopacket2.tlmServXPos, 1); Serial.print(F(","));
  Serial.print(radiopacket2.tlmServXNeg, 1); Serial.print(F(","));
  Serial.print(radiopacket2.tlmServYPos, 1); Serial.print(F(","));
  Serial.print(radiopacket2.tlmServYNeg, 1);
  Serial.print(F(" Sig="));   Serial.print(radiopacket2.tlmSig,  0);
  Serial.print(F(" Vbat="));  Serial.print(radiopacket2.tlmVbat, 2);
  Serial.print(F("V RSSI=")); Serial.print(stats[1].lastRssi);
  Serial.println(F(" dBm"));
}

void onPacket3() {
  Serial.print(F("[PKT3]"));
  Serial.print(F(" Lidar="));    Serial.print(radiopacket3.tlmLidarAlt);
  Serial.print(F(" mm State=")); Serial.print(radiopacket3.tlmState);
  Serial.print(F(" RSSI="));     Serial.print(stats[2].lastRssi);
  Serial.println(F(" dBm"));
}

// ================================================================
//  UPLINK — fill and send command packet
// ================================================================

// These are the values the ground station wants to send up.
// Set them from your UI, serial input, buttons, etc.
uint8_t gs_arm      = 0;
uint8_t gs_abort    = 0;
float   gs_setpoint = 0.0f;

void cmdUpdate() {
  static uint32_t lastMs = 0;
  if (millis() - lastMs < CMD_INTERVAL_MS) return;
  lastMs = millis();

  cmdPacket.cmdArm      = gs_arm;
  cmdPacket.cmdAbort    = gs_abort;
  cmdPacket.cmdSetpoint = gs_setpoint;

  rf69.send((uint8_t*)&cmdPacket, sizeof(cmdPacket));
  rf69.waitPacketSent();   // ~1 ms for 6 bytes
}

// ================================================================
//  rxUpdate() — poll for incoming downlink, never blocks
// ================================================================
void rxUpdate() {
  if (!rf69.available()) return;

  uint8_t buf[RH_RF69_MAX_MESSAGE_LEN];
  uint8_t len = sizeof(buf);

  if (!rf69.recv(buf, &len) || len == 0) return;

  rxDispatch(buf, len, rf69.lastRssi());
}

// ================================================================
//  checkTimeouts() — warns if a downlink type goes silent
// ================================================================
void checkTimeouts() {
  static uint32_t lastCheck = 0;
  if (millis() - lastCheck < 500) return;
  lastCheck = millis();

  const char* names[] = { "PKT1", "PKT2", "PKT3" };
  for (uint8_t i = 0; i < PKT_COUNT; i++) {
    if (!stats[i].everReceived) continue;
    if (millis() - stats[i].lastMs >= PACKET_TIMEOUT_MS) {
      Serial.print(F("WARN: "));
      Serial.print(names[i]);
      Serial.print(F(" silent for "));
      Serial.print((millis() - stats[i].lastMs) / 1000);
      Serial.println(F(" s"));
    }
  }
}

// ================================================================
//  printStats() — called every 10 s
// ================================================================
void printStats() {
  const char* names[] = { "PKT1", "PKT2", "PKT3" };
  Serial.println(F("\n--- RX Stats ---"));
  for (uint8_t i = 0; i < PKT_COUNT; i++) {
    Serial.print(F("  ")); Serial.print(names[i]);
    Serial.print(F("  rx="));   Serial.print(stats[i].count);
    Serial.print(F("  rssi=")); Serial.print(stats[i].lastRssi);
    Serial.print(F(" dBm  age="));
    Serial.print(stats[i].everReceived ? millis() - stats[i].lastMs : 0);
    Serial.println(F(" ms"));
  }
  Serial.println();
}

// ================================================================
//  SETUP
// ================================================================
void setup() {
  Serial.begin(115200);
  while (!Serial && millis() < 3000);
  Serial.println(F("\n=== RFM69 RECEIVER ==="));

  // Verify all downlink sizes are unique
  bool ok = true;
  for (uint8_t i = 0; i < PKT_COUNT; i++) {
    for (uint8_t j = i + 1; j < PKT_COUNT; j++) {
      if (EXPECTED_SIZES[i] == EXPECTED_SIZES[j]) {
        Serial.print(F("FATAL: packet["));
        Serial.print(i); Serial.print(F("] and packet["));
        Serial.print(j); Serial.print(F("] both = "));
        Serial.print(EXPECTED_SIZES[i]);
        Serial.println(F(" bytes — must be unique"));
        ok = false;
      }
    }
  }
  if (!ok) while (1);

  if (!rf69.init()) {
    Serial.println(F("FATAL: RFM69 init failed")); while (1);
  }
  if (!rf69.setFrequency(RF69_FREQ)) {
    Serial.println(F("FATAL: setFrequency failed")); while (1);
  }

  rf69.setTxPower(14, true);
  rf69.setEncryptionKey(enc_key);

  Serial.println(F("Downlink expects:"));
  for (uint8_t i = 0; i < PKT_COUNT; i++) {
    Serial.print(F("  packet[")); Serial.print(i);
    Serial.print(F("] = ")); Serial.print(EXPECTED_SIZES[i]);
    Serial.println(F(" bytes"));
  }
  Serial.print(F("Uplink sending: "));
  Serial.print(sizeof(cmdPacket));
  Serial.println(F(" byte CmdPacket every 200 ms\n"));
}

// ================================================================
//  LOOP
// ================================================================
void loop() {
  rxUpdate();
  cmdUpdate();
  checkTimeouts();

  static uint32_t lastStats = 0;
  if (millis() - lastStats >= 10000) {
    lastStats = millis();
    printStats();
  }
}