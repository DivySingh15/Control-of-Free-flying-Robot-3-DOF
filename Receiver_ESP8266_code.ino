#include <ESP8266WiFi.h>  
#include <espnow.h>       

typedef struct struct_message {
  int pwm1;
  int pwm2;
} struct_message;
struct_message incomingData;

// PWM Speed Control Pins 
const int motorSpeedPin1 = 5;   // D1 -> ENA
const int motorSpeedPin2 = 4;   // D2 -> ENB

// Direction Control Pins 
const int motorDirPin1A = 14;  //IN1---> D5
const int motorDirPin1B = 16;  //IN2---> D0 
const int motorDirPin2A = 12;  //IN3---> D6
const int motorDirPin2B = 0;   //IN4---> D3 

void OnDataRecv(uint8_t * mac, uint8_t *incomingDataBytes, uint8_t len) {
  memcpy(&incomingData, incomingDataBytes, sizeof(incomingData));

  int speed1 = constrain(abs(incomingData.pwm1), 0, 255);
  int speed2 = constrain(abs(incomingData.pwm2), 0, 255);

  analogWrite(motorSpeedPin1, speed1);
  analogWrite(motorSpeedPin2, speed2);

  Serial.print("Recv --> M1 Speed:");
  Serial.print(speed1);
  Serial.print(" | M2 Speed:");
  Serial.println(speed2);
}

void setup() {
  Serial.begin(115200);
  delay(1000);
  
  WiFi.mode(WIFI_STA);

  if (esp_now_init() != 0) {
    Serial.println("Error initializing ESP-NOW on Receiver!");
    return;
  }
  
  esp_now_set_self_role(ESP_NOW_ROLE_SLAVE);
  esp_now_register_recv_cb(OnDataRecv);

  analogWriteRange(255); 
  analogWriteFreq(5000); 

  pinMode(motorSpeedPin1, OUTPUT);
  pinMode(motorSpeedPin2, OUTPUT);
  pinMode(motorDirPin1A, OUTPUT);
  pinMode(motorDirPin1B, OUTPUT);
  pinMode(motorDirPin2A, OUTPUT);
  pinMode(motorDirPin2B, OUTPUT);

  analogWrite(motorSpeedPin1, 0);
  analogWrite(motorSpeedPin2, 0);

  // Fixed direction
  digitalWrite(motorDirPin1A, HIGH);
  digitalWrite(motorDirPin1B, LOW);
  digitalWrite(motorDirPin2A, HIGH);
  digitalWrite(motorDirPin2B, LOW);

  Serial.println("ESP8266 Receiver online. Motors safely initialized to 0 speed.");
}

void loop() {
  // empty — ESP-NOW callback handles everything
}