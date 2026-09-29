#include <Arduino.h>
#include <RH_RF69.h>
#include <SPI.h>
#include <Wire.h>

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
  uint8_t tlmPyro1;
  uint8_t tlmPyro2;

  // timings
  float tlmVOT;
  float tlmMET;

} radiopacket2; // gnss + baro + lidar 4*12 = 48 bytes

struct {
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

struct {
  // camera
  int8_t cmdCamState;

  // motors
  int8_t cmdMotorState;

  //calibrations
  int8_t cmdCalibration;
  
  // test
  int8_t cmdVehTest;

  // servo
  // int8_t cmdServoPos;

  // vehicle controls
  int8_t cmdVehControls;

} commandPacket;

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
  float lastMs;
  int16_t  lastRssi;
  bool     everReceived;
};

static PacketStats stats[8];  // size >= PKT_COUNT


// timing vars
uint32_t transmitMs;
unsigned long timerMS;

/*----------------------------------------------------------------------------------------------------------------------------------------------------------------*/

void setup() {

  // Wire begin
  Wire.begin();
  Wire.setSDA(0);
  Wire.setSCL(1);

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
  Serial.print(radiopacket3.tlmServYPos);
  Serial.print(", ");
  Serial.print(radiopacket3.tlmServXNeg);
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
  Serial.print(radiopacket3.tlmbatVolt);
  Serial.print(", ");

  // gnss additional info
  Serial.print(radiopacket3.tlmgnssVelD);
  Serial.print(", ");
  Serial.print(radiopacket3.tlmgnssAlt);
  Serial.print(", ");

  // watchdog timer and telemetry rate
  Serial.print((millis() - stats[0].lastMs)/100);
  Serial.print(", ");
  Serial.println(1/((millis() - stats[0].lastMs)/100));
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
      // Serial.print(F("WARN: "));
      // Serial.print(names[i]);
      // Serial.print(F(" silent for "));
      Serial.println(((millis() - stats[i].lastMs) / 1000), 2);
      // Serial.println(F(" s"));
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


/* BUTTON HANDLING

First two bits designate the type of system
Last two bits designate the function

0x1 - Cameras
0x1B - Camera ON
0x12 - Camera OFF

0x3 - Motors
0x36 - Motor 70%
0x33 - Motors 20%
0x3D - Motor OFF 0% throttle

0x5 - Calibration
0x58 - Acceleration Calibration
0x53 - Gyro Calibration
0x5F - Ori Calibration
0x51 - LiDar calibration

0x6 - Vehicle Test
0x66 - TVC test
0x6C - Motor test

0x7 - Servo
0x76 - -1 degrees
0x75 - -2 degrees
0x7A - -3 degrees
0x7B - +1 degrees
0x7D - +2 degrees
0x7F - +3 degrees

0xF - Vehicle Controls
0xFD - Auto launch
0xF4 - Land vehicle

*/

// read GCS command

void readGCS(){

  // set all command states to a null value therefore only one state changes when the button is pressed and packet transmitted
  commandPacket.cmdCamState = -1;
  commandPacket.cmdMotorState = -1;
  commandPacket.cmdCalibration = -1;
  commandPacket.cmdVehTest = -1;
  commandPacket.cmdVehControls = -1;


  // if button pressed update state
  if (Serial.available()) {
    char data = Serial.read();

    switch(data)
    {
      /*---------------------------------------------------------------------------------- CAMERA --------------------------------------------------------------------------------------------------*/
      case 0x1B: // camera ON

        commandPacket.cmdCamState = 1;
        break;

      case 0x12: // camera OFF

        commandPacket.cmdCamState = 0;
        break;

      /*----------------------------------------------------------------------------------- MOTORS --------------------------------------------------------------------------------------------------*/

      case 0x36: // Motors 70%

        commandPacket.cmdMotorState = 7;
        break;

      case 0x33: // Motors 20%

        commandPacket.cmdMotorState = 2;
        break;
      
      case 0x3D: // Motors 0%/OFF

        commandPacket.cmdMotorState = 0;
        break;
      
      /*--------------------------------------------------------------------------------- CALIBRATION --------------------------------------------------------------------------------------------------*/
      
      case 0x58: // Accel Calib

        commandPacket.cmdCalibration = 0;
        break;
      
      case 0x53: // Gyro Calib

        commandPacket.cmdCalibration = 1;
        break;
      
      case 0x5F: // Ori Calib

        commandPacket.cmdCalibration = 2;
        break;
      
      case 0x51: // LiDaR Calib

        commandPacket.cmdCalibration = 3;
        break;
      
      /*--------------------------------------------------------------------------------- VEHICLE TESTS --------------------------------------------------------------------------------------------------*/
      
      case 0x66: // TVC Testing

        commandPacket.cmdVehTest = 0;
        break;

      case 0x6C: // Motor Test

        commandPacket.cmdVehTest = 1;
        break;

      /*--------------------------------------------------------------------------------------- SERVO --------------------------------------------------------------------------------------------------*/

      // case 0x76: // -1 degrees

      //   commandPacket.cmdServoPos = 0;
      //   break;

      // case 0x75: // -2 degrees

      //   commandPacket.cmdServoPos = 1;
      //   break;

      // case 0x7A: // -3 degrees

      //   commandPacket.cmdServoPos = 2;
      //   break;
      
      // case 0x7B: // +1 degrees

      //   commandPacket.cmdServoPos = 3;
      //   break;

      // case 0x7D: // +2 degrees

      //   commandPacket.cmdServoPos = 4;
      //   break;

      // case 0x7F: // +3 degrees

      //   commandPacket.cmdServoPos = 5;
      //   break;

      /*----------------------------------------------------------------------------------- VEHICLE CONTROLS --------------------------------------------------------------------------------------------------*/
      
      case 0xFD: // Auto launch

        commandPacket.cmdVehControls = 0;
        break;

      case 0xF4: // Land vehicle  

        commandPacket.cmdVehControls = 1;
        break;

    }
  } 
}

// packet transmission
void cmdUpdate(){

  // send packets
  if (millis() - transmitMs >= 96){
    transmitMs = millis();

    readGCS();

    rf69.send((uint8_t *)&commandPacket, sizeof(commandPacket));
    rf69.waitPacketSent();
  }
}


void loop() {
  // rxUpdate();
  // checkTimeouts();

  if (Serial.available()){
    cmdUpdate(); // only send commands when a button is pressed
  }
  else{
    rxUpdate();
    checkTimeouts();
  }
}