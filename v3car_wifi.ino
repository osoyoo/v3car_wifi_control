/*  ___   ___  ___  _   _  ___   ___   ____ ___  ____  
 * / _ \ /___)/ _ \| | | |/ _ \ / _ \ / ___) _ \|    \ 
 *| |_| |___ | |_| | |_| | |_| | |_| ( (__| |_| | | | |
 * \___/(___/ \___/ \__  |\___/ \___(_)____)___/|_|_|_|
 *                  (____/ 
 * Arduino Smart Car Tutorial Lesson 5
 * Tutorial URL https://osoyoo.com/?p=61243
 * CopyRight www.osoyoo.com
 * This project will show you how to make Osoyoo robot car in auto drive mode and avoid obstacles
 */
#include <ServoTimer2.h>
const char* WIFI_SSID = "***";     //replace *** with your wifi ssid
const char* WIFI_PASSWORD = "***"; //replace *** with your wifi password
#include "SoftwareSerial.h"
#define SOFT_RX 4    // Softserial RX port
#define SOFT_TX 5    //Softserial TX port
SoftwareSerial Serial1(SOFT_RX, SOFT_TX); // RX, TX (D4, D5)
//Define L298N Dual H-Bridge Motor Controller Pins
#define RightDirectPin1  12    //Right Motor direction pin 1 to MODEL-X IN1 grey
#define RightDirectPin2  11    //Right Motor direction pin 1 to MODEL-X IN2 yellow
#define speedPinL 6    //Left PWM pin connect MODEL-X ENB brown
#define LeftDirectPin1  7    //Left Motor direction pin 1 to MODEL-X IN3 green
#define LeftDirectPin2  8   //Left Motor direction pin 1 to MODEL-X IN4 white
#define speedPinR 9    // RIGHT PWM pin connect MODEL-X ENA blue
int track_speed = 100 ;    //tracking speed
#define SPEED   150  //avoidance motor speed
#define BACK_SPEED  120     //back speed
#define LPT 2 
/* Define Sensor/Servo Pins */
#define SERVO_PIN 3  
#define Echo_PIN  2  
#define Trig_PIN  10 

/*Tracking Sensor From left to right IR 1,2,3,4,5 connect to A0-A3 ,D13*/
#define LFSensor_1 13   
#define LFSensor_2 A3
#define LFSensor_3 A2
#define LFSensor_4 A1
#define LFSensor_5 A0
/* Speed and Distance Settings */
#define FAST_SPEED  250
#define LOW_SPEED  90
#define TURN_SPEED  180

const int distancelimit = 30;           
const int sidedistancelimit = 30;
const int turntime = 250;
const int backtime = 300;

int leftscanval, centerscanval, rightscanval, ldiagonalscanval, rdiagonalscanval;
int distance;
int numcycles = 0;
int thereis;
ServoTimer2 head; 

enum DS
{
  MANUAL_DRIVE,
  AUTO_DRIVE_LF, //line follow
  AUTO_DRIVE_UO  //ultrasonic obstruction
}Drive_Status=MANUAL_DRIVE;

enum DN
{ 
  GO_ADVANCE, 
  GO_LEFT, 
  GO_RIGHT,
  GO_BACK,
  STOP_STOP,
  DEF
}Drive_Num=DEF;
String WorkMode="?";
void go_Advance(void)  //Forward
{
  digitalWrite(RightDirectPin1, HIGH);
  digitalWrite(RightDirectPin2,LOW);
  digitalWrite(LeftDirectPin1,HIGH);
  digitalWrite(LeftDirectPin2,LOW);
  set_Motorspeed(SPEED,SPEED);
}
void go_Left()  //Turn left
{
  digitalWrite(RightDirectPin1, HIGH);
  digitalWrite(RightDirectPin2,LOW);
  digitalWrite(LeftDirectPin1,LOW);
  digitalWrite(LeftDirectPin2,HIGH);
  set_Motorspeed(BACK_SPEED,TURN_SPEED);
}
void go_Right()  //Turn right
{
  digitalWrite(RightDirectPin1, LOW);
  digitalWrite(RightDirectPin2,HIGH);
  digitalWrite(LeftDirectPin1,HIGH);
  digitalWrite(LeftDirectPin2,LOW);
  set_Motorspeed(TURN_SPEED,BACK_SPEED);
}
void go_Back()  //Reverse
{
  digitalWrite(RightDirectPin1, LOW);
  digitalWrite(RightDirectPin2,HIGH);
  digitalWrite(LeftDirectPin1,LOW);
  digitalWrite(LeftDirectPin2,HIGH);
  set_Motorspeed(BACK_SPEED,BACK_SPEED);
}
void stop_Stop()    //Stop
{
  digitalWrite(RightDirectPin1, LOW);
  digitalWrite(RightDirectPin2,LOW);
  digitalWrite(LeftDirectPin1,LOW);
  digitalWrite(LeftDirectPin2,LOW);
  set_Motorspeed(0,0);
}

void set_Motorspeed(int SPEED_L,int SPEED_R)
{
  analogWrite(speedPinL,SPEED_L); 
  analogWrite(speedPinR,SPEED_R);   
}

/* --- Sensor Function --- */
int watch() {
  long echo_distance;
  digitalWrite(Trig_PIN, LOW); delayMicroseconds(5);                                                                              
  digitalWrite(Trig_PIN, HIGH); delayMicroseconds(15);
  digitalWrite(Trig_PIN, LOW);
  echo_distance = pulseIn(Echo_PIN, HIGH);
  echo_distance = echo_distance * 0.01657; 
  return round(echo_distance);
}

/* --- Environment Scanning --- */
String watchsurrounding() {
  int obstacle_status = B100000;
  
  // Center
  head.write(1500); 
  delay(150);
  centerscanval = watch();
  if(centerscanval < distancelimit) { stop_Stop(); obstacle_status |= B100; }

  // Left Diagonal
  head.write(1750); 
  delay(150);
  ldiagonalscanval = watch();
  if(ldiagonalscanval < distancelimit) { stop_Stop();   obstacle_status |= B1000; }

  // Full Left
  head.write(2200); 
  delay(300);
  leftscanval = watch();
  if(leftscanval < sidedistancelimit) { stop_Stop();  obstacle_status |= B10000; }

  // Right Diagonal
  head.write(1100); 
  delay(150);
  rdiagonalscanval = watch();
  if(rdiagonalscanval < distancelimit) { stop_Stop();  obstacle_status |= B10; }

  // Full Right
  head.write(750); 
  delay(300);
  rightscanval = watch();
  if(rightscanval < sidedistancelimit) { stop_Stop(); obstacle_status |= 1; }

  // Back to Center
  head.write(1500); 
  delay(300);
  
  String obstacle_str = String(obstacle_status, BIN);
  return obstacle_str.substring(1, 6);
}

//Obstacle Avoidance
void auto_avoidance() {
  numcycles++;
  if(numcycles >= LPT) {
    stop_Stop();
    String obstacle_sign = watchsurrounding();
    if(obstacle_sign == "10000") { set_Motorspeed(FAST_SPEED, SPEED); go_Advance(); delay(turntime); stop_Stop(); }
    else if(obstacle_sign == "00001") { set_Motorspeed(SPEED, FAST_SPEED); go_Advance(); delay(turntime); stop_Stop(); }
    else if(obstacle_sign.charAt(2) == '1') { // Path blocked ahead
      go_Right(); set_Motorspeed(TURN_SPEED, TURN_SPEED); delay(turntime); stop_Stop();
    }
    numcycles = 0;
  } else {
    set_Motorspeed(SPEED, SPEED); go_Advance(); delay(backtime); stop_Stop();
  }

  distance = watch();
  if (distance < distancelimit) {
    go_Right(); set_Motorspeed(SPEED, FAST_SPEED); delay(backtime);
    thereis++;
  } else {
    thereis = 0;
  }
  
  if (thereis > 20) { stop_Stop(); thereis = 0; }
}
void do_Drive_Tick()
{

  if(Drive_Status == MANUAL_DRIVE)
  {
    switch (Drive_Num) 
    {
      case GO_ADVANCE:
          go_Advance();
          Serial.println("go ahead");
        //  delay(AHEAD_TIME); 
          break;
      case GO_LEFT: 
          go_Left();
        //  delay(LEFT_TURN_TIME); 
       Serial.println("TURN left");
          break;
      case GO_RIGHT:  
          go_Right();
        //  delay(LEFT_TURN_TIME); 
         Serial.println("TURN right");
          break;
      case GO_BACK: 
          go_Back();
         // delay(BACK_TIME); 
      Serial.println("GO back");
          break;
      case STOP_STOP: 
          stop_Stop();
        //  JogTime = 0;
           Serial.println("STOP");
          break;
      default:
          break;
    }

  }
  else if(Drive_Status==AUTO_DRIVE_LF)
  {
     // Serial.println("lineTracking");
      lineTracking();
      //auto_tracking();
  }
  else if(Drive_Status==AUTO_DRIVE_UO)
  {                  
   // Serial.println("go OBSTACLE");
    auto_avoidance();
  }
}
//Reading Tracking Sensor
String readSensors()
{
  int s1 = digitalRead(LFSensor_1);   // Far Left
  int s2 = digitalRead(LFSensor_2);   // Left
  int s3 = digitalRead(LFSensor_3);   // Center
  int s4 = digitalRead(LFSensor_4);  // Right
  int s5 = digitalRead(LFSensor_5);  // Far Right

  // Create 5-digit string
  String sensorString = String(s1) + String(s2) + String(s3) + String(s4) + String(s5);

  // Print sensor values for debugging
 // Serial.print("Sensors: ");
  //Serial.println(sensorString);

  return sensorString;
}

// Line tracking function
void lineTracking()
{
  String sensors = readSensors();
  

  // Track based on sensor pattern string
  // 0 = Black line detected, 1 = White ground detected

  if (sensors == "11011") {
    // Center sensor on black line: Go straight
      Serial.print (sensors);
    Serial.println(" Go Straight");
    go_Advance();
    set_Motorspeed(SPEED,SPEED);
  }
  else if (sensors == "10011") {
    // Left and center on black: Line is on left, turn LEFT
      Serial.print (sensors);
    Serial.println(" Slit left");
    go_Advance();
    set_Motorspeed(LOW_SPEED,SPEED);
  }
  else if (sensors == "10111") {
    // Left sensor on black: Line is more to left, turn LEFT stronger
      Serial.print (sensors);
    Serial.println(" Left turn");
    go_Advance();
    set_Motorspeed(LOW_SPEED,FAST_SPEED);
  }
  else if (sensors == "00111" || sensors == "01111") {
    // Far left sensors on black: Line is far left, sharp LEFT turn
      Serial.print (sensors);
    Serial.println(" Sharp Left turn");
    go_Left();
    set_Motorspeed(LOW_SPEED, TURN_SPEED);
  }
  else if (sensors == "11001") {
    // Center and right on black: Line is on right, turn RIGHT
    Serial.println("Slight Right turn");
    go_Advance();
    set_Motorspeed(TURN_SPEED,LOW_SPEED);
  }
  else if (sensors == "11101") {
    // Right sensor on black: Line is more to right, turn RIGHT stronger
        Serial.println("Right turn");
    go_Advance();
    set_Motorspeed(FAST_SPEED,LOW_SPEED); 
  }
  else if (sensors == "11100" || sensors == "11110") {
    // Far right sensors on black: Line is far right, sharp RIGHT turn
        Serial.println("Sharp Right turn");
    go_Right();
    set_Motorspeed(TURN_SPEED,LOW_SPEED); 
  }
  else if (sensors == "11111") {
    // All sensors on white: No line detected, continue forward slowly
      Serial.print (sensors);
        Serial.println(" Go Back if out of track ");
    go_Back();
    set_Motorspeed(LOW_SPEED,LOW_SPEED); 
  }
  else if (sensors == "00000") {
    // All sensors on black: Might be intersection or end, stop
      Serial.print (sensors);
    Serial.println(" Stop in all black area");
    stop_Stop();
  }
  else {
      Serial.println (sensors);
    go_Advance();
    set_Motorspeed(LOW_SPEED,LOW_SPEED); 
  }
}

const int UDP_PORT = 8888;

void setup() {
  pinMode(RightDirectPin1, OUTPUT); 
  pinMode(RightDirectPin2, OUTPUT); 
  pinMode(speedPinL, OUTPUT);  
  pinMode(LeftDirectPin1, OUTPUT);
  pinMode(LeftDirectPin2, OUTPUT); 
  pinMode(speedPinR, OUTPUT); 
  pinMode(Trig_PIN, OUTPUT); 
  pinMode(Echo_PIN, INPUT);
 
  
  stop_Stop();//stop move
  // Initialize Serial Monitor
  Serial.begin(9600);
  //Serial.println("=== ESP32-C3 WiFi Bridge ===");
  Serial.println("Initializing...");

  // Start communication with ESP32 at default baud rate 115200
  Serial1.begin(115200);
  delay(1000);

  // Step 1: Test AT communication
 // Serial.println("Testing AT connection...");
  sendATCommand("AT", 1000);

  // Step 2: Change baud rate to 9600
 // Serial.println("Changing baud rate to 9600...");
  sendATCommand("AT+UART_CUR=9600,8,1,0,0", 2000);
  Serial1.flush();
  // Switch Arduino side to 9600 baud
  Serial1.end();
  delay(500);
  Serial1.begin(9600);
  delay(500);
  sendATCommand("AT+BLEINIT=0", 2000);

  // Step 3: Test communication at new baud rate
 // Serial.println("Testing new baud rate...");
  sendATCommand("AT", 1000);

  // Step 4: Set WiFi mode to Station
 // Serial.println("Setting WiFi mode to Station...");
  sendATCommand("AT+CWMODE=1", 2000);

  // Step 5: Connect to WiFi
  //Serial.print("Connecting to WiFi: ");
  //Serial.println(WIFI_SSID);
  String connectCmd = "AT+CWJAP=\"" + String(WIFI_SSID) + "\",\"" + String(WIFI_PASSWORD) + "\"";
  sendATCommand(connectCmd, 10000); // WiFi connection may take longer

  // Step 6: Get IP address
  Serial.println("Getting IP address...");
  sendATCommand("AT+CIFSR", 2000);

  // Step 7: Enable multiple connections
  //Serial.println("Enabling multiple connections...");
  sendATCommand("AT+CIPMUX=1", 2000);

  // Step 8: Start UDP server on port 8888
  startUDPServer();
  // Test Servo
  head.attach(SERVO_PIN); 
  head.write(2250);  
  delay(1000);
  head.write(750); // 90 degrees center
  delay(1000);
  head.write(1500); // 90 degrees center
  delay(1000);
}

void loop() {
  // Check if data is available from ESP32
  if (Serial1.available()) {
    // Read all available characters
    String response = "";
    unsigned long startTime = millis();

    // Collect data for up to 100ms
    while (millis() - startTime < 100) {
      while (Serial1.available()) {
        char c = Serial1.read();
        response += c;
        startTime = millis(); // Reset timer when data arrives
      }
    }

    // Parse UDP messages
    if (response.length() > 0) {
      // Parse all UDP messages (format: +IPD,0,5:ST=46)
      int searchStart = 0;
      while (true) {
        int ipdIndex = response.indexOf("+IPD", searchStart);
        if (ipdIndex < 0) {
          break; // No more messages
        }

        // Find the colon after this +IPD
        int colonIndex = response.indexOf(':', ipdIndex);
        if (colonIndex >= 0) {
          // Extract message after the colon until newline
          String message = "";
          for (int i = colonIndex + 1; i < response.length(); i++) {
            char c = response.charAt(i);
            // Stop at newline or carriage return
            if (c == '\r' || c == '\n') {
              break;
            }
            message += c;
          }

          if (message.length() > 0) {
            Serial.print("MSG: ");
            Serial.println(message);
            switch (message[0]) {  // Serial control instructions
              case 'A':
                Drive_Status = MANUAL_DRIVE;
                Drive_Num = GO_ADVANCE;
                WorkMode = "GO_ADVANCE";
                break;
              case 'L':
                Drive_Status = MANUAL_DRIVE;
                Drive_Num = GO_LEFT;
                WorkMode = "GO_LEFT";
                break;
              case 'R':
                Drive_Status = MANUAL_DRIVE;
                Drive_Num = GO_RIGHT;
                WorkMode = "GO_RIGHT";
                break;
              case 'B':
                Drive_Status = MANUAL_DRIVE;
                Drive_Num = GO_BACK;
                WorkMode = "GO_BACK";
                break;
              case 'E':
                Drive_Status = MANUAL_DRIVE;
                Drive_Num = STOP_STOP;
                WorkMode = "STOP_STOP";
                break;
              case 'O':
                Drive_Status = AUTO_DRIVE_UO;
                WorkMode = "OBSTACLE";
                break;
              case 'T':
                Drive_Status = AUTO_DRIVE_LF;
                WorkMode = "TRACKING";
                break;
              case 'G':
                track_speed = track_speed + 10;
                if (track_speed > 200) track_speed = 200;
                break;
              case 'J':
                track_speed = track_speed - 10;
                if (track_speed < 80) track_speed = 80;
                break;
              default:
                break;
            }  // END OF ACTION SWITCH
          }

          // Move search position past this message
          searchStart = colonIndex + message.length() + 1;
        } else {
          break;
        }
      }

      if (response.indexOf("+IPD") >= 0) {
        Serial.println();
      }

      // Check if UDP connection was closed (happens with empty packets)
      if (response.indexOf("0,CLOSED") >= 0) {
        delay(1000);
        startUDPServer();
      }
    }
  }
  do_Drive_Tick();
  // Small delay to prevent overwhelming the serial buffer
  delay(10);
}

// Function to send AT command and wait for response
void sendATCommand(String command, int timeout) {
  // Clear any existing data in buffer
  while (Serial1.available()) {
    Serial1.read();
  }

  // Send command
  Serial1.println(command);

  // Wait for response
  unsigned long startTime = millis();
  String response = "";

  while (millis() - startTime < timeout) {
    while (Serial1.available()) {
      char c = Serial1.read();
      response += c;
    }

    // Check if we got OK or ERROR
    if (response.indexOf("OK") >= 0 || response.indexOf("ERROR") >= 0) {
      break;
    }
  }

  // Extract and print IP address from CIFSR response
  if (command.indexOf("AT+CIFSR") >= 0) {
    int staipIdx = response.indexOf("+CIFSR:STAIP,\"");
    if (staipIdx >= 0) {
      int startIdx = staipIdx + 14; // Length of "+CIFSR:STAIP,\""
      int endIdx = response.indexOf("\"", startIdx);
      if (endIdx > startIdx) {
        String ipAddress = response.substring(startIdx, endIdx);
        Serial.print("IP Address,\"");
        Serial.print(ipAddress);
        Serial.println("\"");
        Serial.println("Your car is ready to go!");
      }
    }
  }

  delay(500);
  
}

// Function to start UDP server
void startUDPServer() {
  // Mode 2: UDP will automatically change remote IP/port when receiving data
  String udpCmd = "AT+CIPSTART=0,\"UDP\",\"0.0.0.0\"," + String(UDP_PORT) + "," + String(UDP_PORT) + ",2";
  sendATCommand(udpCmd, 3000);
}
