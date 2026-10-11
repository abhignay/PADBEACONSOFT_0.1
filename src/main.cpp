#include <Arduino.h>
#include <SPI.h>
#include <Wire.h>
#include <RH_RF69.h>
#include "I2CTransfer.h"
#include <Adafruit_NeoPixel.h>

/*                                                               DEFINES AND VARIABLES
-----------------------------------------------------------------------------------------------------------------------------------------------------------------*/

// LEDs
int LED1 = 6;
int LED2 = 7;

Adafruit_NeoPixel neoPix = Adafruit_NeoPixel(1, 16);

//rf69 init
#define RF69_FREQ 434.0
#define RFM69_CS 5
#define RFM69_INT 14

RH_RF69 rf69(RFM69_CS, RFM69_INT);

// TFAC
I2CTransfer TFAC;
volatile bool newData = false;


// telemetry vars
#pragma pack(push, 1) // identical byte layout and size
struct __attribute__((packed)) {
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

struct __attribute__((packed)) {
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
  uint8_t tlmPyro1;
  uint8_t tlmPyro2;

  // timings
  float tlmVOT;
  float tlmMET;

} radiopacket2; // gnss + baro + lidar 4*12 = 48 bytes

struct __attribute__((packed)) {
  // servo values
  int16_t tlmServXPos;
  int16_t tlmServXNeg;
  int16_t tlmServYPos;
  int16_t tlmServYNeg;
  int16_t tlmServStatus;

  // esc
  float tlmESC_Thrttle;

  // tlm general
  float tlmSig;
  int16_t tlmState;

  // bat voltage
  float tlmbatVolt;

  // additional gnss data
  float tlmgnssVelD;
  float tlmgnssAlt;

} radiopacket3; // servos + tlm general + other misc

struct __attribute__((packed)) {
  // camera
  int8_t cmdCamState = -1;

  // motors
  int8_t cmdMotorState = -1;

  //calibrations
  int8_t cmdCalibration = -1;
  
  // test
  int8_t cmdVehTest = -1;

  // servo
  // int8_t cmdServoPos;

  // vehicle controls
  int8_t cmdVehControls = -1;

  // transmission stuff
  uint8_t cmdID;

} commandPacket;

#pragma pack(pop)

// tlm timing
uint32_t transmitMs; // packet 1

// packets are sent in a "burst" structured as a queue
struct BurstEntry {
  const uint8_t* ptr; // the packet struct
  uint8_t len; // length of packet
};

// macro for packet and size
#define PKT(s)  { (const uint8_t*)&(s), sizeof(s) }

static const BurstEntry BURST_ENTRIES[] = {
  // all the packets we need
  PKT(radiopacket),
  PKT(radiopacket2),
  PKT(radiopacket3),
};

static const uint8_t BURST_COUNT = 
  (uint8_t)(sizeof(BURST_ENTRIES) / sizeof(BURST_ENTRIES[0]));

//  BURST STATE MACHINE

enum BurstState : uint8_t {
  BURST_IDLE,        // waiting for the next interval
  BURST_RECEIVE,     // recieving packets ONLY
  BURST_SEND,        // call rf69.send() for current packet
  BURST_WAIT_TX,     // poll radio.mode() - no blocking
  BURST_GAP          // tiny non-blocking pause between packets
};

static BurstState burstState    = BURST_IDLE;
static uint8_t    burstIdx      = 0;          // which packet in the burst
static uint32_t   lastBurstMs   = 0;          // when the last burst started
static uint32_t   gapDeadline   = 0;          // millis() target for gap end
static uint32_t   rxStartMs     = 0;          // when we entered BURST_RECEIVE
static const uint32_t RX_TIMEOUT_MS = 50;     // give up on a partial packet


static bool radioIsReceiving() {
  return rf69.spiRead(RH_RF69_REG_27_IRQFLAGS1) & RH_RF69_IRQFLAGS1_SYNADDRESSMATCH;
}

/*------------------------------------------------------------------FUNCTIONS----------------------------------------------------------------------------------------------*/

void recvfltData(){ // recieve data from TFAC over I2C

  // use this variable to keep track of how many
  // bytes we've processed from the receive buffer
  uint16_t recSize = 0;

  recSize = TFAC.rxObj(radiopacket, recSize);

  recSize = TFAC.rxObj(radiopacket2, recSize);

  recSize = TFAC.rxObj(radiopacket3, recSize);

}

// supplied as a reference - persistent allocation required
const functionPtr callbackArr[] = { recvfltData };

// data transmission
void onRequest() {
  Wire.write((uint8_t*)&commandPacket, sizeof(commandPacket));
}
///////////////////////////////////////////////////////////////////

void setup() {

  // serial begin
  Serial.begin(9600);

  // Wire begin
  Wire.setSDA(0);
  Wire.setSCL(1);
  Wire.begin(0x09);
  
 // Creating flight computer object
  configST myConfig;
  myConfig.debug        = true;
  myConfig.callbacks    = callbackArr;
  myConfig.callbacksLen = sizeof(callbackArr) / sizeof(functionPtr);
  
  // starting i2c comms with TFAC
  TFAC.begin(Wire, myConfig);
  Wire.onRequest(onRequest);

  //spi INIT
  SPI.setSCK(2);
  SPI.setMISO(4);
  SPI.setMOSI(3);
  SPI.begin();

  // LED setup
  pinMode(LED1, OUTPUT);
  pinMode(LED2, OUTPUT);
  neoPix.begin();
  neoPix.show();
  neoPix.setBrightness(255);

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

void PerformGroundCommand(const uint8_t* buf, uint8_t len) {
  memcpy(&commandPacket, buf, len); // copy data to struct

}

void sendPackets() {
  switch (burstState) {

    // ----------------------------------------------------------
     case BURST_IDLE: {
      neoPix.setPixelColor( 0, 0, 255, 255); // green
      neoPix.show();
      // a complete packet is waiting, or one is mid-air: go receive it
      if (rf69.available() || radioIsReceiving()) {
        rxStartMs  = millis();
        burstState = BURST_RECEIVE;
        break;
      }

      if (millis() - lastBurstMs >= 190) {
        lastBurstMs = millis();
        burstIdx    = 0;
        burstState  = BURST_SEND;
      }
      break;
    }

    case BURST_RECEIVE: {
      // listen for ground command
      if (rf69.available()) {
        uint8_t buf[RH_RF69_MAX_MESSAGE_LEN];
        uint8_t len = sizeof(buf);
        if (rf69.recv(buf, &len) && len > 0) {
          PerformGroundCommand(buf, len);
          Serial.println("packet recvd");
          digitalWrite(LED1, HIGH);
        }
      }
      else if (millis() - rxStartMs > RX_TIMEOUT_MS) {
        burstState = BURST_IDLE;               // partial/garbled packet, bail out
      }
      break;
    }

    // ----------------------------------------------------------
    // case BURST_SEND: {
    //   if (burstIdx >= BURST_COUNT) { // all packets sent
    //     burstState = BURST_IDLE;
    //     break;
    //   }

    //   const BurstEntry& e = BURST_ENTRIES[burstIdx];

    //   // Validate size — rf69.send() silently returns false if > 60
    //   if (e.len > RH_RF69_MAX_MESSAGE_LEN) {
    //     Serial.print(F("ERROR: packet "));
    //     Serial.print(burstIdx);
    //     Serial.print(F(" is "));
    //     Serial.print(e.len);
    //     Serial.println(F(" bytes — exceeds 60-byte limit, skipped"));
    //     burstIdx++;
    //     break;  // skip this packet, try the next one next loop
    //   }

    //   if (rf69.send(e.ptr, e.len)) {
    //     burstState = BURST_WAIT_TX;

    //   } else {
    //     // send() failed (radio busy or error) — retry next loop
    //     Serial.print(F("WARN: send() busy for packet "));
    //     Serial.println(burstIdx);
    //   }
    //   break;
    // }

    case BURST_SEND: {
      neoPix.setPixelColor( 0, 255, 0, 0); // green
      neoPix.show();
      if (burstIdx >= BURST_COUNT) { burstState = BURST_IDLE; break; }
      const BurstEntry& e = BURST_ENTRIES[burstIdx];
      if (e.len > RH_RF69_MAX_MESSAGE_LEN) { burstIdx++; break; }

      // guard: only attempt send if we're confident the radio is truly idle
      if (rf69.mode() == RHGenericDriver::RHModeTx) {
        // stuck — bail this burst rather than risk a blocking call
        burstState = BURST_IDLE;
        break;
      }

      if (rf69.send(e.ptr, e.len)) {
        burstState = BURST_WAIT_TX;
      }
      break;
    }

    // ----------------------------------------------------------
    case BURST_WAIT_TX: {
      neoPix.setPixelColor( 0, 255, 0, 0); // green
      neoPix.show();
      // Poll radio mode — returns immediately if still transmitting
      if (rf69.mode() != RHGenericDriver::RHModeTx) {
        // TX complete — start inter-packet gap
        gapDeadline = millis() + 7;
        burstIdx++;
        burstState  = BURST_GAP;
      }
      break;
    }

    // ----------------------------------------------------------
    case BURST_GAP: {
      // Non-blocking pause before sending the next packet
      if (millis() >= gapDeadline) {
        burstState = BURST_SEND;
      }
      digitalWrite(LED1, LOW);
      neoPix.setPixelColor( 0, 255, 0, 0); // green
      neoPix.show();
      break;
    }
  }
}

void loop() {
  if (newData) {
    newData = false;
  }

  sendPackets();


}