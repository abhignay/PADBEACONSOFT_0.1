// ================================================================
//  RFM69 BURST RECEIVER — non-blocking
//
//  Matches the burst transmitter exactly.
//  Identifies packets by size — each struct must be a unique size.
//  No ACKs (transmitter doesn't expect them).
//  No waitPacketSent(), no delay(), no blocking anywhere.
// ================================================================

#include <RH_RF69.h>
#include <Arduino.h>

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
//  How long before a packet type is considered "lost"
// ----------------------------------------------------------------
#define PACKET_TIMEOUT_MS  1000

// ================================================================
//  STRUCTS — must be byte-for-byte identical to the transmitter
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
} radiopacket2;

struct Packet3_t {
  int16_t tlmLidarAlt;
  int32_t tlmState;
} radiopacket3;

// Add new structs here — then add a case in rxDispatch() below

#pragma pack(pop)

// ================================================================
//  PACKET REGISTRY
//  Mirrors the transmitter's BURST_ENTRIES array.
//  Used at startup to verify all sizes are unique (catches bugs).
// ================================================================
static const uint8_t EXPECTED_SIZES[] = {
  sizeof(radiopacket),
  sizeof(radiopacket2),
  sizeof(radiopacket3),
  // sizeof(radiopacket4),  <- add when you add a struct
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

static PacketStats stats[8];  // size >= PKT_COUNT

// ================================================================
//  rxDispatch()
//  Identifies packet by size, copies bytes, calls handler.
// ================================================================
void rxDispatch(const uint8_t* buf, uint8_t len, int16_t rssi) {

  int8_t idx = -1;
  for (uint8_t i = 0; i < PKT_COUNT; i++) {
    if (len == EXPECTED_SIZES[i]) { idx = i; break; }
  }

  if (idx < 0) {
    Serial.print(F("WARN: unknown packet size="));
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

// ================================================================
//  HANDLERS — put your processing / forwarding logic here
// ================================================================

void onPacket1() {
  Serial.print(F("[PKT1]"));
  Serial.print(F(" Acc="));
  Serial.print(radiopacket.tlmAccX, 2);  Serial.print(F(","));
  Serial.print(radiopacket.tlmAccY, 2);  Serial.print(F(","));
  Serial.print(radiopacket.tlmAccZ, 2);
  Serial.print(F(" | Gyro="));
  Serial.print(radiopacket.tlmGyroX, 2); Serial.print(F(","));
  Serial.print(radiopacket.tlmGyroY, 2); Serial.print(F(","));
  Serial.print(radiopacket.tlmGyroZ, 2);
  Serial.print(F(" | Vel="));
  Serial.print(radiopacket.tlmVelX, 2);  Serial.print(F(","));
  Serial.print(radiopacket.tlmVelY, 2);  Serial.print(F(","));
  Serial.print(radiopacket.tlmVelZ, 2);
  Serial.print(F(" | Ori="));
  Serial.print(radiopacket.tlmOriX, 2);  Serial.print(F(","));
  Serial.print(radiopacket.tlmOriY, 2);  Serial.print(F(","));
  Serial.print(radiopacket.tlmOriZ, 2);
  Serial.print(F(" | Alt="));   Serial.print(radiopacket.tlmBaroAlt,  1);
  Serial.print(F(" Pres="));    Serial.print(radiopacket.tlmBaroPres, 1);
  Serial.print(F(" Temp="));    Serial.print(radiopacket.tlmBaroTem,  1);
  Serial.print(F(" | RSSI="));  Serial.print(stats[0].lastRssi);
  Serial.println(F(" dBm"));
}

void onPacket2() {
  Serial.print(F("[PKT2]"));
  Serial.print(F(" Pyro="));
  Serial.print(radiopacket2.tlmPyro1, 0); Serial.print(F(","));
  Serial.print(radiopacket2.tlmPyro2, 0);
  Serial.print(F(" | GNSS fix="));
  Serial.print(radiopacket2.tlmGNSSfix,    0);
  Serial.print(F(" sats="));
  Serial.print(radiopacket2.tlmGNSSsats,   0);
  Serial.print(F(" posUnc="));
  Serial.print(radiopacket2.tlmGNSSposUnc, 2);
  Serial.print(F(" velUnc="));
  Serial.print(radiopacket2.tlmGNSSvelUnc, 2);
  Serial.print(F(" | Serv="));
  Serial.print(radiopacket2.tlmServXPos, 1); Serial.print(F(","));
  Serial.print(radiopacket2.tlmServXNeg, 1); Serial.print(F(","));
  Serial.print(radiopacket2.tlmServYPos, 1); Serial.print(F(","));
  Serial.print(radiopacket2.tlmServYNeg, 1);
  Serial.print(F(" | Sig="));   Serial.print(radiopacket2.tlmSig,    0);
  Serial.print(F(" | RSSI="));  Serial.print(stats[1].lastRssi);
  Serial.println(F(" dBm"));
}

void onPacket3() {
  Serial.print(F("[PKT3]"));
  Serial.print(F(" Lidar="));    Serial.print(radiopacket3.tlmLidarAlt);
  Serial.print(F(" mm | State="));Serial.print(radiopacket3.tlmState);
  Serial.print(F(" | RSSI="));   Serial.print(stats[2].lastRssi);
  Serial.println(F(" dBm"));
}

// ================================================================
//  checkTimeouts() — warns if a packet type goes silent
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
//  printStats() — call periodically for a reception summary
// ================================================================
void printStats() {
  const char* names[] = { "PKT1", "PKT2", "PKT3" };
  Serial.println(F("\n--- RX Stats ---"));
  for (uint8_t i = 0; i < PKT_COUNT; i++) {
    Serial.print(F("  "));
    Serial.print(names[i]);
    Serial.print(F("  rx="));    Serial.print(stats[i].count);
    Serial.print(F("  rssi="));  Serial.print(stats[i].lastRssi);
    Serial.print(F(" dBm  age="));
    Serial.print(stats[i].everReceived ? millis() - stats[i].lastMs : 0);
    Serial.println(F(" ms"));
  }
  Serial.println();
}

// ================================================================
//  rxUpdate() — call every loop iteration, returns immediately
// ================================================================
void rxUpdate() {
  if (!rf69.available()) return;

  uint8_t buf[RH_RF69_MAX_MESSAGE_LEN];
  uint8_t len = sizeof(buf);

  if (!rf69.recv(buf, &len) || len == 0) return;

  rxDispatch(buf, len, rf69.lastRssi());
}

// ================================================================
//  SETUP
// ================================================================
void setup() {
  Serial.begin(115200);
  while (!Serial && millis() < 3000);
  Serial.println(F("\n=== RFM69 BURST RECEIVER ==="));

  // ---- Verify all packet sizes are unique ----
  // If two structs share a size, rxDispatch() can't tell them apart.
  bool ok = true;
  for (uint8_t i = 0; i < PKT_COUNT; i++) {
    for (uint8_t j = i + 1; j < PKT_COUNT; j++) {
      if (EXPECTED_SIZES[i] == EXPECTED_SIZES[j]) {
        Serial.print(F("FATAL: packet["));
        Serial.print(i);
        Serial.print(F("] and packet["));
        Serial.print(j);
        Serial.print(F("] both = "));
        Serial.print(EXPECTED_SIZES[i]);
        Serial.println(F(" bytes — sizes must be unique!"));
        ok = false;
      }
    }
  }
  if (!ok) while (1);

  if (!rf69.init()) {
    Serial.println(F("FATAL: RFM69 init failed"));
    while (1);
  }
  if (!rf69.setFrequency(RF69_FREQ)) {
    Serial.println(F("FATAL: setFrequency failed"));
    while (1);
  }

  rf69.setTxPower(14, true);
  rf69.setEncryptionKey(enc_key);

  Serial.println(F("Listening for:"));
  for (uint8_t i = 0; i < PKT_COUNT; i++) {
    Serial.print(F("  packet["));
    Serial.print(i);
    Serial.print(F("] = "));
    Serial.print(EXPECTED_SIZES[i]);
    Serial.println(F(" bytes"));
  }
  Serial.println();
}

// ================================================================
//  LOOP
// ================================================================
void loop() {
  rxUpdate();
  checkTimeouts();

  static uint32_t lastStats = 0;
  if (millis() - lastStats >= 10000) {
    lastStats = millis();
    printStats();
  }
}