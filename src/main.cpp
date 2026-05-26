#include <Arduino.h>
#include <RH_RF69.h>
#include <SPI.h>

/*                                                               DEFINES AND VARIABLES
-----------------------------------------------------------------------------------------------------------------------------------------------------------------*/

// LEDs
int LED1 = 6;
int LED2 = 7;

//rf69 init
#define RF69_FREQ 434.0
#define RFM69_CS 5
#define RFM69_INT 14

RH_RF69 rf69(RFM69_CS, RFM69_INT);


// telemetry vars
#pragma pack(push, 1) // identical byte layout and size
struct {
  // raw imu data
  float tlmAccX;
  float tlmAccY;
  float tlmAccZ;
  float tlmGyroX;
  float tlmGyroY;
  float tlmGyroZ;

  // imu integrated data
  float tlmVelX;
  float tlmVelY;
  float tlmVelZ;
  float tlmOriX;
  float tlmOriY;
  float tlmOriZ;
  float tlmposXi;

} radiopacket; // inertial data 4*13 = 52 bytes

struct {
  // gnss stuff
  float tlmGNSSfix;
  float tlmGNSSsats;
  float tlmGNSSposUnc;
  float tlmGNSSvelUnc;

  // baro
  float tlmBaroAlt;
  float tlmBaroPres;
  float tlmBaroTem;

  // lidar
  int16_t tlmLidarAlt;

  // pyro shit
  float tlmPyro1;
  float tlmPyro2;

  // timings
  float tlmVOT;
  float tlmMET;

} radiopacket2; // gnss + baro + lidar 4*12 = 48 bytes

struct {
  // servo values
  uint8_t tlmServXPos;
  uint8_t tlmServXNeg;
  uint8_t tlmServYPos;
  uint8_t tlmServYNeg;
  int16_t tlmServStatus;

  // esc
  float tlmESC_Thrttle;

  // tlm general
  float tlmSig;
  int16_t tlmState;

  // bat voltage
  float tlmbatVolt;

} radiopacket3; // servos + tlm general + other misc

#pragma pack(pop)

//  PACKET REGISTRY
//  Mirrors the transmitter's BURST_ENTRIES array.
//  Used at startup to verify all sizes are unique (catches bugs).
static const uint8_t EXPECTED_SIZES[] = {
  sizeof(radiopacket),
  sizeof(radiopacket2),
  sizeof(radiopacket3),
};


static const uint8_t PKT_COUNT =
  sizeof(EXPECTED_SIZES) / sizeof(EXPECTED_SIZES[0]);

  //  PER-PACKET STATS
  struct PacketStats {
  uint32_t count;
  uint32_t lastMs;
  int16_t  lastRssi;
  bool     everReceived;
};

static PacketStats stats[8];  // size >= PKT_COUNT


// timing vars
uint32_t transmitMs;
unsigned long timerMS;

/*----------------------------------------------------------------------------------------------------------------------------------------------------------------*/

void setup() {

  // serial begin
  Serial.begin(9600);

  //spi INIT
  SPI.setSCK(2);
  SPI.setMISO(4);
  SPI.setMOSI(3);
  SPI.begin();

  // LED setup
  pinMode(LED1, OUTPUT);
  pinMode(LED2, OUTPUT);

  // rfm69 init
  if (!rf69.init()) {
    Serial.println("RFM69 radio init failed");
    while (1);
  }
  Serial.println("RFM69 radio init OK!");
  // Defaults after init are 434.0MHz, modulation GFSK_Rb250Fd250, +13dbM (for low power module)
  // No encryption
  if (!rf69.setFrequency(RF69_FREQ)) {
    Serial.println("setFrequency failed");
  }

  rf69.setTxPower(20, true);


  // rfm69 encryption
  uint8_t key[] = { 0x01, 0x02, 0x03, 0x04, 0x05, 0x06, 0x07, 0x08,
                    0x01, 0x02, 0x03, 0x04, 0x05, 0x06, 0x07, 0x08};
  rf69.setEncryptionKey(key);
  
}

/*----------------------------------------------------------------------------------------------------------------------------------------------------------------*/
// packet reception

//  HANDLERS

void onPacket1() {

  // raw imu data
  Serial.print(radiopacket.tlmAccX);  
  Serial.print(", ");
  Serial.print(radiopacket.tlmAccY);  
  Serial.print(", ");
  Serial.print(radiopacket.tlmAccZ);
  Serial.print(", ");
  Serial.print(radiopacket.tlmGyroX);
  Serial.print(", ");
  Serial.print(radiopacket.tlmGyroY);
  Serial.print(", ");
  Serial.print(radiopacket.tlmGyroZ);
  Serial.print(", ");

  // imu integrated data
  Serial.print(radiopacket.tlmVelX);
  Serial.print(", ");
  Serial.print(radiopacket.tlmVelY);
  Serial.print(", ");
  Serial.print(radiopacket.tlmVelZ);
  Serial.print(", ");
  Serial.print(radiopacket.tlmOriX);
  Serial.print(", ");
  Serial.print(radiopacket.tlmOriY);
  Serial.print(", ");
  Serial.print(radiopacket.tlmOriZ);
  Serial.print(", ");
  Serial.print(radiopacket.tlmposXi);
  Serial.print(", ");

}

void onPacket2() {

  // gnss stuff
  Serial.print(radiopacket2.tlmGNSSfix);
  Serial.print(", ");
  Serial.print(radiopacket2.tlmGNSSsats);
  Serial.print(", ");
  Serial.print(radiopacket2.tlmGNSSposUnc);
  Serial.print(", ");
  Serial.print(radiopacket2.tlmGNSSvelUnc);
  Serial.print(", ");

  // baro
  Serial.print(radiopacket2.tlmBaroAlt);
  Serial.print(", ");
  Serial.print(radiopacket2.tlmBaroPres);
  Serial.print(", ");
  Serial.print(radiopacket2.tlmBaroTem);
  Serial.print(", ");

  // lidar
  Serial.print(radiopacket2.tlmLidarAlt);
  Serial.print(", ");

  // pyro
  Serial.print(radiopacket2.tlmPyro1);
  Serial.print(", ");
  Serial.print(radiopacket2.tlmPyro2);
  Serial.print(", ");

  // timing
  Serial.print(radiopacket2.tlmVOT);
  Serial.print(", ");
  Serial.print(radiopacket2.tlmMET);
  Serial.print(", ");
 
}

void onPacket3() {

  // servo
  Serial.print(radiopacket3.tlmServXPos);
  Serial.print(", ");
  Serial.print(radiopacket3.tlmServXNeg);
  Serial.print(", ");
  Serial.print(radiopacket3.tlmServYPos);
  Serial.print(", ");
  Serial.print(radiopacket3.tlmServYNeg);
  Serial.print(", ");
  Serial.print(radiopacket3.tlmServStatus);
  Serial.print(", ");

  // esc
  Serial.print(radiopacket3.tlmESC_Thrttle);
  Serial.print(", ");

  // tlm general
  Serial.print(stats[2].lastRssi);
  Serial.print(", ");
  Serial.print(radiopacket3.tlmState);
  Serial.print(", ");
  
  // bat volt
  Serial.println(radiopacket3.tlmbatVolt);
}

//  checkTimeouts() — warns if a packet type goes silent
void checkTimeouts() {
  static uint32_t lastCheck = 0;
  if (millis() - lastCheck < 500) return;
  lastCheck = millis();

  const char* names[] = { "PKT1", "PKT2", "PKT3" };

  for (uint8_t i = 0; i < PKT_COUNT; i++) {
    if (!stats[i].everReceived) continue;
    if (millis() - stats[i].lastMs >= 1000) {
      Serial.print(F("WARN: "));
      Serial.print(names[i]);
      Serial.print(F(" silent for "));
      Serial.print((millis() - stats[i].lastMs) / 1000);
      Serial.println(F(" s"));
    }
  }
}

//  printStats() — call periodically for a reception summary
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

//  rxUpdate() — call every loop iteration, returns immediately
void rxUpdate() {
  if (!rf69.available()) return;

  uint8_t buf[RH_RF69_MAX_MESSAGE_LEN];
  uint8_t len = sizeof(buf);

  if (!rf69.recv(buf, &len) || len == 0) return;

  rxDispatch(buf, len, rf69.lastRssi());
}

/*----------------------------------------------------------------------------------------------------------------------------------------------------------------*/


// packet transmission
void sendPackets(){
  
  // send packets
  if (millis() - transmitMs >= 500){
    transmitMs = millis();
    rf69.send((uint8_t *)&radiopacket, sizeof(radiopacket));
    rf69.waitPacketSent();
  }
}


void loop() {
  rxUpdate();
  checkTimeouts();
}