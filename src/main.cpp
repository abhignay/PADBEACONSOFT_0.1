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

  // baro/alt data
  float tlmBaroAlt;
  float tlmBaroPres;
  float tlmBaroTem;
  int16_t tlmLidarAlt;

} radiopacket;

struct {
  // pyro shit
  float tlmPyro1;
  float tlmPyro2;

  // gnss stuff
  float tlmGNSSfix;
  float tlmGNSSsats;
  float tlmGNSSposUnc;
  float tlmGNSSvelUnc;

  // servo values
  float tlmServXPos;
  float tlmServXNeg;
  float tlmServYPos;
  float tlmServYNeg;
  float tlmServStatus;

  // tlm general
  float tlmSig;
  int tlmState;

} radiopacket2;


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

// packet transmission

void sendPackets(){
  // // tlm packet data update
  // radiopacket.countDown = countDWN;
  // radiopacket.holdStatus = digitalRead(holdButton);
  // radiopacket.armStatus = digitalRead(armButton);
  
  // send packets
  if (millis() - transmitMs >= 500){
    transmitMs = millis();
    rf69.send((uint8_t *)&radiopacket, sizeof(radiopacket));
    rf69.waitPacketSent();
  }
}



void recvPackets(){
  if (rf69.available()) {
    uint8_t buf[RH_RF69_MAX_MESSAGE_LEN];
    uint8_t len = sizeof(buf);

    if (rf69.recv(buf, &len)) {

      // packet 1 
      if (len == sizeof(radiopacket)) {  // Ensure correct size
        memcpy(&radiopacket, buf, sizeof(radiopacket));  // Copy received data into struct
        Serial.print("RadioPacket1 Data: ");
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
        
        Serial.print(radiopacket.tlmBaroAlt);
        Serial.print(", ");
        Serial.print(radiopacket.tlmBaroPres);
        Serial.print(", ");
        Serial.print(radiopacket.tlmBaroTem);
        Serial.print(", ");
        Serial.println(radiopacket.tlmLidarAlt);

        
      }

      // packet 2
      if (len == sizeof(radiopacket2)) {  // Ensure correct size
        memcpy(&radiopacket2, buf, sizeof(radiopacket2));  // Copy received data into struct
        
        Serial.print("Radiopacket 2 Data: ");
        Serial.print(radiopacket2.tlmPyro1);
        Serial.print(", ");
        Serial.print(radiopacket2.tlmPyro2);
        Serial.print(", ");

        Serial.print(radiopacket2.tlmGNSSfix);
        Serial.print(", ");
        Serial.print(radiopacket2.tlmGNSSsats);
        Serial.print(", ");
        Serial.print(radiopacket2.tlmGNSSposUnc);
        Serial.print(", ");
        Serial.print(radiopacket2.tlmGNSSvelUnc);
        Serial.print(", ");

        Serial.print(radiopacket2.tlmServXPos);
        Serial.print(", ");
        Serial.print(radiopacket2.tlmServXNeg);
        Serial.print(", ");
        Serial.print(radiopacket2.tlmServYPos);
        Serial.print(", ");
        Serial.print(radiopacket2.tlmServYNeg);
        Serial.print(", ");
        Serial.print(radiopacket2.tlmServStatus);
        Serial.print(", ");

        Serial.print(radiopacket2.tlmSig);
        Serial.print(", ");
        Serial.println(radiopacket2.tlmState);

      }
    }
  }
}

void loop() {
  recvPackets();
}