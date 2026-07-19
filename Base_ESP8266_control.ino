#include <ESP8266WiFi.h>          // ESP8266 specific WiFi Library
#include <espnow.h>               // ESP8266 specific ESP-NOW Library

// 1. Defining Hardware Pin for NodeMCU ESP8266
const int encoderPinA = 5;       // D1 pin on NodeMCU board--> ChannelA
const int encoderPinB = 4;       // D2 pin on NodeMCU board--> ChannelB

volatile long encoderCount = 0;  // encoder variables
long lastPosition = -999;

// --- KINEMATICS CONFIGURATION ---
const float PPR = 600.0;          //  encoder's  Pulses Per Revolution
const float resolutionMode = 4.0; // 4X decoding cause both pin interrupt on change 
const float CPR = PPR * resolutionMode; 

// velocity calculation variables
long prevCount = 0;
unsigned long prevVelocityTime = 0; 

// Error Variables
float angleRadians = 0.0;
float angularVelocityRadSec = 0.0;
float positionError = 0.0;
float velocityError = 0.0;

// Reference Target 
const float refPosition = 6.5;
const float refVelocity = 0.0;

// Math constants
const float TWO_PI_CONST = 6.28318530718; 
const float A = 2.1479;
const float B = 4.8033;

// --------------------------------

unsigned long lastSerialSendTime = 0;
const unsigned long serialInterval = 5; //data sent every 5ms
 
// Peer ESP8266's MAC Address
uint8_t receiverMac[] = {0x4C, 0xEB, 0xD6, 0x1F, 0x89, 0xB7};       

// Shared data structure 
typedef struct struct_message {
  int pwm1;
  int pwm2;
} struct_message;
struct_message myData;     // myData named structure 

void ICACHE_RAM_ATTR encoderISR_A() {
  int A = digitalRead(encoderPinA);
  int B = digitalRead(encoderPinB);
  if (A == B) {
    encoderCount++;
  } else {
    encoderCount--;
  }
}

void ICACHE_RAM_ATTR encoderISR_B() {
  int A = digitalRead(encoderPinA);
  int B = digitalRead(encoderPinB);
  if (A != B) {
    encoderCount++;
  } else {
    encoderCount--;
  }
}

void setup() {
  Serial.begin(115200); 
  
  pinMode(encoderPinA, INPUT_PULLUP);    // encoder input pin
  pinMode(encoderPinB, INPUT_PULLUP);
  attachInterrupt(digitalPinToInterrupt(encoderPinA), encoderISR_A, CHANGE);
  attachInterrupt(digitalPinToInterrupt(encoderPinB), encoderISR_B, CHANGE);
  WiFi.mode(WIFI_STA);
  
  if (esp_now_init() != 0) {                         // initiallizing WIFI Station
    Serial.println("Error initializing ESP_NOW");
    return;
  }

  esp_now_set_self_role(ESP_NOW_ROLE_CONTROLLER);

  if (esp_now_add_peer(receiverMac, ESP_NOW_ROLE_SLAVE, 1, NULL, 0) != 0) {
    Serial.println("Failed to add peer");
    return;
  }
  
  prevVelocityTime = micros();
}

void loop() {
  // TASK_A: Stream data and compute Kinematics every 5ms
  unsigned long currentTimeMs = millis();
  if (currentTimeMs - lastSerialSendTime >= serialInterval) {
    unsigned long currentTimeUs = micros();
    

    // Safely copy volatile encoder variable
    noInterrupts();
    long currentCount = encoderCount;
    interrupts();
    
    // Calculating Absolute Angle in Rad
    angleRadians = (currentCount / CPR) *TWO_PI_CONST ;
    
    // Calculating Angular Velocity (Rad/S)
    long deltaCount = currentCount - prevCount;
    unsigned long deltaTimeUs = currentTimeUs - prevVelocityTime;
    
    if (deltaTimeUs > 0) {
      // Delta angle in Rad divided by delta time in sec (microseconds / 1,000,000.0)
      float deltaAngleRad = (deltaCount / CPR)* TWO_PI_CONST ;
      float deltaTimeSec = deltaTimeUs / 1000000.0;
      angularVelocityRadSec = deltaAngleRad / deltaTimeSec;
    }

    // Calculating Errors
    positionError = refPosition - angleRadians;
    velocityError = refVelocity - angularVelocityRadSec;
    

    // Calculating Control Force 
    //U =[Motor1_F   = [A  B;    * [ positionError;
    //    Motor2_F]     -A  -B]      velocityError]

    float Motor1_F = A * positionError + B * velocityError;
    float Motor2_F = -A * positionError + -B * velocityError;

    //--- force to pwm mapping ----
    const float maxForce = 12.0;
    
    float scaledPWM1 = abs( Motor1_F) * 255/maxForce;
    float scaledPWM2 = abs( Motor2_F) * 255/maxForce;


    if (Motor1_F >= 0) {
      myData.pwm1 = constrain((int)scaledPWM1, 0, 255);
      myData.pwm2 = 0; 
    } 
    else {
      myData.pwm1 = 0;
      myData.pwm2 = constrain((int)scaledPWM2, 0, 255);
    }


    // TASK : Send datapack across the wireless link
    esp_now_send(receiverMac, (uint8_t *) &myData, sizeof(myData));

    
    Serial.print("currentposition:");
   // Serial.print(currentCount); 
   // Serial.print("   ,Angleturned:");
   // Serial.print(angleRadians, 4); // Printed with 4 decimal places for precision in radians
   // Serial.print("   ,Angularvelocity:");
  //  Serial.print(angularVelocityRadSec, 4);
    Serial.print("   ,PosError:");
    Serial.print(positionError, 4);
    Serial.print("   ,VelError:");
    Serial.print(velocityError, 4);
    Serial.print("   ,motor1force");
    Serial.print(Motor1_F, 2);
    Serial.print("   ,motor2Force:");
    Serial.print(Motor2_F, 2);
    Serial.print("   ,pwm1:");
    Serial.print(scaledPWM1, 2);
    Serial.print("   ,pwm2:");
    Serial.println(scaledPWM2, 2);

    // Update tracking states
    prevCount = currentCount;
    prevVelocityTime = currentTimeUs;
    lastSerialSendTime = currentTimeMs;
  }
      
}
