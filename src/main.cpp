#include <Arduino.h>
#include "TM1637Display.h"
#include <RH_RF69.h>
#include <SPI.h>

#define CLK 0
#define DIO 1

int py1LED = 6;
int py2LED = 7;

// display init
TM1637Display display(CLK, DIO);

int rst = 9;
int fire = 11;
int arm = 12;
int hold = 10;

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


//rf69 init
#define RF69_FREQ 434.0
#define RFM69_CS 5
#define RFM69_INT 14

RH_RF69 rf69(RFM69_CS, RFM69_INT);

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
  pinMode(rst, INPUT_PULLUP);
  pinMode(fire, INPUT_PULLUP);
  pinMode(arm, INPUT_PULLUP);
  pinMode(hold, INPUT_PULLUP);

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

unsigned long blinkMS;
int x = 1;
void blinkSTBY(){
  if (millis() - blinkMS >= 500){

    if (x == 1){
      display.setSegments(stby);
      x = 2;
    }
    else if (x == 2){
      display.clear();
      x = 1;

    }
    
    
    blinkMS = millis();
  }


}

int start = -21;

unsigned long timerMS;
void timer(){
  if(start != 0){
    if (millis() - timerMS >= 1000){
    timerMS = millis();
    
    start += 1;
    display.showNumberDec(start);
    }
  }

  if (start == 0){
    if (millis() - blinkMS >= 250){

    if (x == 1){
      display.showNumberDec(0000);
      x = 2;
    }
    else if (x == 2){
      display.clear();
      x = 1;

    }
    
    
    blinkMS = millis();
  }
    
  }
  
  
}

int packetnum = 0;
void sendPackets(){
  int radiopacket = start;
  // itoa(packetnum++, radiopacket+13, 10);

  // Send a message!
  rf69.send((uint8_t *)radiopacket,2);
  rf69.waitPacketSent();
}

int fired = 0;
uint32_t transmitMs;

void loop() {

  Serial.println("hi");
  if (digitalRead(rst) == LOW){
    start = -21;
    fired = 0;
  }

  if((digitalRead(arm) == LOW) && (fired != 1)){
    blinkSTBY();
  }
  else if (digitalRead(arm) == HIGH){
    display.setSegments(safe);

  }

  if ((((digitalRead(fire) == LOW)) or (fired == 1)) && (digitalRead(arm) == LOW) && (digitalRead(hold) == LOW)){
    timer();
    fired = 1;

    if (millis() - transmitMs >= 500){
      sendPackets();
    }

  }


}