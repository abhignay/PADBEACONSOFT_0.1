#include <Arduino.h>
#include "TM1637Display.h"
#include <RH_RF69.h>
#include <SPI.h>


/*                                                               DEFINES AND VARIABLES
-----------------------------------------------------------------------------------------------------------------------------------------------------------------*/

#define CLK 0
#define DIO 1

int py1LED = 6;
int py2LED = 7;

// display init
TM1637Display display(CLK, DIO);


// display preSet
uint8_t stby[] = {
  SEG_A | SEG_F | SEG_G | SEG_C | SEG_D,      // S
  SEG_F | SEG_G | SEG_E | SEG_D,              // t
  SEG_F | SEG_E | SEG_D | SEG_C | SEG_G,      // b
  SEG_F | SEG_G | SEG_B | SEG_C | SEG_D      // y
};

uint8_t safe[] = {
  SEG_A | SEG_F | SEG_G | SEG_C | SEG_D,          // s
  SEG_E | SEG_F | SEG_A | SEG_B | SEG_G | SEG_C,  // a
  SEG_E | SEG_G | SEG_F | SEG_A,                  // f
  SEG_D | SEG_E | SEG_G | SEG_F | SEG_A           // e
};

// buttons
int rstButton = 9;
int fireButton = 11;
int armButton = 12;
int holdButton = 10;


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

  // baro data
  float tlmBaroAlt;
  float tlmBaroPres;
  float tlmBaroTem;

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

} radiopacket2;


// timing vars
unsigned long blinkMS;
uint32_t transmitMs;
unsigned long timerMS;

// countdown sequence vars
int countDWN_STATE = 0;
int countDWN = -21;
int switchFlag = 1;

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
  pinMode(py1LED, OUTPUT);
  pinMode(py2LED, OUTPUT);

  // button pinmode set
  pinMode(rstButton, INPUT_PULLUP);
  pinMode(fireButton, INPUT_PULLUP);
  pinMode(armButton, INPUT_PULLUP);
  pinMode(holdButton, INPUT_PULLUP);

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

  // display init
  display.setBrightness(7); // Set the brightness of the display (0-7)
  display.clear(); // Clear the display
  display.setSegments(safe);


  
}


void blinkSTBY(){
  // blink the standby text on screen
  if (millis() - blinkMS >= 500){

    if (switchFlag == 1){
      display.setSegments(stby);
      switchFlag = 2;
    }
    else if (switchFlag == 2){
      display.clear();
      switchFlag = 1;
    }
    blinkMS = millis();
  }
}


void AutoSequence(){

  // auto sequence starts from T-20 and ends at T 0
  if(countDWN != 0){
    if (millis() - timerMS >= 1000){
    timerMS = millis();
    
    countDWN += 1;
    display.showNumberDec(countDWN);
    }
  }


  // when auto sequence has hit T = 0, the 0 will blink
  if (countDWN == 0){
    if (millis() - blinkMS >= 250){

    if (switchFlag == 1){
      display.showNumberDec(0000);
      switchFlag = 2;
    }
    else if (switchFlag == 2){
      display.clear();
      switchFlag = 1;

    }
    
    
    blinkMS = millis();
  }
    
  }
  
  
}

// void sendPackets(){
//   // // tlm packet data update
//   // radiopacket.countDown = countDWN;
//   // radiopacket.holdStatus = digitalRead(holdButton);
//   // radiopacket.armStatus = digitalRead(armButton);
  
//   // send packets
//   if (millis() - transmitMs >= 500){
//     transmitMs = millis();
//     rf69.send((uint8_t *)&radiopacket, sizeof(radiopacket));
//     rf69.waitPacketSent();
//   }
// }

enum PacketType : uint8_t {
  TYPE_TELEMETRY = 1,
  TYPE_STATUS = 2
};

void recvPackets(){
  if (rf69.available()) {


    Serial.println("Availble");
    uint8_t buf[RH_RF69_MAX_MESSAGE_LEN];
    uint8_t len = sizeof(buf);
    if (rf69.recv(buf, &len)) {

      PacketType type = static_cast<PacketType>(buf[0]);

      if (type == TYPE_TELEMETRY && len == sizeof(radiopacket)) {  // Ensure correct size
        memcpy(&radiopacket, buf, sizeof(radiopacket));  // Copy received data into struct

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

        
      }

      if (type == TYPE_STATUS && len == sizeof(radiopacket2)) {  // Ensure correct size
        memcpy(&radiopacket2, buf, sizeof(radiopacket2));  // Copy received data into struct
        
        Serial.print(", ");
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

        Serial.println(radiopacket2.tlmSig);

      }
    }
  }
}

void loop() {
  recvPackets();

}