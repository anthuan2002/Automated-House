/*
ALEJANDRO ARTEAGA
SANTIAGO RAFAEL

AUTOMATED HOUSE PROJECT FINAL DELIVERY
DECEMBER 8, 2024
*/ 

// Libraries
#include <Arduino.h>
#include <ezButton.h>
#include <ESP32Servo.h>
#include <Wire.h>
#include <Adafruit_GFX.h>
#include <Adafruit_SSD1306.h>
#include <LiquidCrystal_I2C.h>
#include "Adafruit_SHT31.h"
#include <ESP_Mail_Client.h>
#include <WiFi.h>
#include "FS.h"
#include "SD.h"
#include <SPI.h>
#include "time.h"

// Pin definitions
#define BUTTON_PIN 26                               // GPIO Button
#define SWITCH_PIN 14                               // GPIO Switch
#define LEDOUT_GPIO 4                               // GPIO LED Outside
#define LEDIN_GPIO 15                               // GPIO LED Inside
#define RGB_RED_GPIO 27                             // GPIO for RGB Red LED
#define RGB_GREEN_GPIO 12                           // GPIO for RGB Green LED
#define RGB_BLUE_GPIO 13                            // GPIO for RGB Blue LED
#define MAG_GPIO 16                                 // GPIO Magnetic Sensor
#define BUZZER_GPIO 33                              // GPIO Buzzer
#define LIGHT_SENSOR_PIN 35                          // GPIO pin for the photoresistor
#define IR_SENSOR_OUTSIDE_PIN 34                    // IR sensor outside
#define IR_SENSOR_INSIDE_PIN 25                     // IR sensor inside
#define SERVO_PIN 17                                // GPIO for servo

#define DEBOUNCETIME 50                             // Debounce time 
#define SHORT_PRESS_TIME 500                        // Short press duration (ms)
#define LONG_PRESS_TIME 3000                        // Long press duration (ms)
Servo myServo;                                      // Naming servo

#define SCREEN_WIDTH 128                            // OLED width,  in pixels
#define SCREEN_HEIGHT 64                            // OLED height, in pixels

#define SDA_PIN 21                                  // SDA pinout 
#define SCL_PIN 22                                  // SCL pinout

// FreeRTOS mutex
SemaphoreHandle_t i2cMutex;

// Declare queues
QueueHandle_t queueButton;
QueueHandle_t queueSwitch;
QueueHandle_t queueMagSensor;
QueueHandle_t queueAlarm;
QueueHandle_t queueIntruder;
QueueHandle_t queueBuzzer;
QueueHandle_t lightSensorQueue;
QueueHandle_t tempSensorQueue;
QueueHandle_t carQueue;
QueueHandle_t carStateQueue;
QueueHandle_t queueBTNGRG;
QueueHandle_t queueGRGST;
QueueHandle_t tempQueue;
QueueHandle_t humQueue;
QueueHandle_t queueEmail;

// Timers
hw_timer_t *timer = NULL;                          // Hardware timer
TimerHandle_t buzzerOnTimer;                       // Buzzer On timer
TimerHandle_t buzzerOffTimer;                      // Buzzer Of timer
TimerHandle_t buzzer2MinTimer;                     // 2 minutes timer

// Function declarations
void taskButton(void * Parameters);
void taskSwitch(void * Parameters);
void taskInLED(void * Parameters);
void taskOutLED(void * Parameters);
void taskAlarm(void * Parameters);
void taskMagSensor(void * Parameters);
void taskBuzzer(void *Parameters);
void IRAM_ATTR readLightSensor();   
void setupRGB(int r, int g, int b);
void taskManualControl(void * Parameters);
void taskServoControl(void * Parameters);
void taskSensorControl(void * Parameters);
void tempSensorTimerCallback(TimerHandle_t xTimer);
void buzzerOnCallback(TimerHandle_t xTimer);
void buzzerOffCallback(TimerHandle_t xTimer);
void buzzer2MinCallback(TimerHandle_t xTimer);
void reportOLED(void * Parameters);
void taskReadTemperature(void * parameter);
void taskReadHumidity(void * parameter);
void taskDisplayLCD(void * parameter);

// SD New Features
void initSDCard();
unsigned long getTime();
void writeFile(fs::FS &fs, const char *path, const char *message);
void appendFile(fs::FS &fs, const char *path, const char *message);
void taskSD(void * Parameters);

// Task email
void sendEmailTask(void* param);

void IRAM_ATTR handleOutsideCarDetection() {
  int carOutside = 1;  
  xQueueSendFromISR(carQueue, &carOutside, NULL);
}

void IRAM_ATTR handleInsideCarDetection() {
  int carInside = 2;  
  xQueueSendFromISR(carQueue, &carInside, NULL);
}

// create an OLED display object connected to I2C
Adafruit_SSD1306 oled(SCREEN_WIDTH, SCREEN_HEIGHT, &Wire, -1);

// SHT31 and LCD configuration
Adafruit_SHT31 sht31 = Adafruit_SHT31();
LiquidCrystal_I2C lcd(0x27, 16, 2);

// Wi-Fi credentials
const char* ssid = "Santi USA HS";                            // Name of SSID (wifi)
const char* password = "mariscos";                            // Password of wifi

// Api Get Time
const char* ntpServer = "pool.ntp.org";

// Email credentials and server settings
const char* smtpServer = "smtp.gmail.com";                    // Gmail SMTP server
const int smtpPort = 465;                                     // Gmail SMTP port
const char* emailUser = "testemailembedded@gmail.com";        // Test email address
const char* emailPassword = "kuyn cxzr mrap eyxx";            // App password from email
const char* recipientEmail = "testemailembedded@gmail.com";   // Test recipient's email

SMTPSession smtp;

// Setup function
void setup() {
  Serial.begin(9600);
  pinMode(LEDIN_GPIO, OUTPUT);                              // Set the LED pin as an output (Inside LED)
  pinMode(LEDOUT_GPIO, OUTPUT);                             // Set the LED pin as an output (Outside LED)
  pinMode(MAG_GPIO, INPUT_PULLUP);                          // Set the Magnetic pin as input-pullup (Door Sensor)
  pinMode(BUZZER_GPIO, OUTPUT);                             // Set the buzzer pin as an output (for alarm sound)
  pinMode(RGB_RED_GPIO, OUTPUT);                            // Set the red color of the RGB LED as an output
  pinMode(RGB_GREEN_GPIO, OUTPUT);                          // Set the green color of the RGB LED as an output
  pinMode(RGB_BLUE_GPIO, OUTPUT);                           // Set the blue color of the RGB LED as an output
  pinMode(LIGHT_SENSOR_PIN, INPUT);                         // Setup light sensor pin
  
  Wire.begin(SDA_PIN, SCL_PIN);

  initSDCard();

  // Mutex initialization
  i2cMutex = xSemaphoreCreateMutex();
  if (i2cMutex == NULL) {
    Serial.println("Failed to create I2C Mutex");
    while(1);  
  }

  // initialize OLED display with I2C address 0x3C
  if (!oled.begin(SSD1306_SWITCHCAPVCC, 0x3C)) {
    Serial.println(F("failed to start SSD1306 OLED"));
    while (1);
  }

  oled.clearDisplay();
  oled.display();

  // Initialize SHT31 sensor
  if (!sht31.begin(0x44)) {
    Serial.println("No SHT31 Sensor.");
    while (1);
  }

  // Initialize LCD
  lcd.init();
  lcd.backlight();
  lcd.print("Starting...");
  delay(9000);
  lcd.clear();

  // Buzzer Timers
  buzzerOnTimer = xTimerCreate("Buzzer On Timer", pdMS_TO_TICKS(1000), pdFALSE, NULL, buzzerOnCallback);              // Create a timer for turning the buzzer on for 1 second
  buzzerOffTimer = xTimerCreate("Buzzer Off Timer", pdMS_TO_TICKS(1000), pdFALSE, NULL, buzzerOffCallback);           // Create a timer for turning the buzzer off for 1 second
  buzzer2MinTimer = xTimerCreate("Buzzer 2 Min Timer", pdMS_TO_TICKS(120000), pdFALSE, 0, buzzer2MinCallback);        // Create a timer for stopping the buzzer after 2 minutes (120,000 ms)

  // Create Queues
  queueButton = xQueueCreate(5, sizeof(int));               // Queue for Button
  queueSwitch = xQueueCreate(5, sizeof(int));               // Queue for Switch
  queueMagSensor = xQueueCreate(5, sizeof(int));            // Queue for Magnetic sensor 
  queueAlarm = xQueueCreate(5, sizeof(int));                // Queue for Alarm
  queueIntruder = xQueueCreate(5, sizeof(int));             // Queue for Intruder
  queueBuzzer = xQueueCreate(5, sizeof(int));               // Queue for Buzzer
  lightSensorQueue = xQueueCreate(5, sizeof(bool));         // Queue for Lightsensor
  tempSensorQueue = xQueueCreate(5, sizeof(float));         // Queue for Temperature sensor
  carQueue = xQueueCreate(5, sizeof(int));                  // Queue for Car sensoring
  carStateQueue = xQueueCreate(5, sizeof(bool));            // Queue for Car control state
  queueGRGST = xQueueCreate(5, sizeof(int));                // Queue for info of garage state
  tempQueue = xQueueCreate(5, sizeof(float));               // Queue for the temperature of sht31
  humQueue = xQueueCreate(5, sizeof(float));                // Queue for the humidity of sht31
  queueEmail = xQueueCreate(5, sizeof(int));                // Queue for the email information

  // Creating the tasks and assigning importance
  xTaskCreate(taskButton,       "Task Button",          1024, NULL, 3, NULL);
  xTaskCreate(taskSwitch,       "Task Switch",          1024, NULL, 2, NULL);
  xTaskCreate(taskInLED,        "Task Inside LED",      1024, NULL, 1, NULL);
  xTaskCreate(taskOutLED,       "Task Outside LED",     1024, NULL, 1, NULL);
  xTaskCreate(taskAlarm,        "Task Alarm",           1024, NULL, 3, NULL);
  xTaskCreate(taskMagSensor,    "Task Magnetic Sensor", 1024, NULL, 4, NULL);
  xTaskCreate(taskBuzzer,       "Task Buzzer",          1024, NULL, 2, NULL);
  xTaskCreate(taskServoControl, "Servo Control",        1000, NULL, 1, NULL);
  xTaskCreate(taskManualControl, "Manual Control",      1000, NULL, 1, NULL);
  xTaskCreate(taskSensorControl, "Sensor Control",      1000, NULL, 1, NULL);
  xTaskCreate(reportOLED,        "report OLED",         10000, NULL, 0, NULL);
  xTaskCreate(taskReadTemperature, "Read Temperature",  10000, NULL, 1, NULL);
  xTaskCreate(taskReadHumidity, "Read Humidity",        10000, NULL, 1, NULL);
  xTaskCreate(taskSD,           "Task SD",              10000, NULL, 1, NULL);
  xTaskCreate(sendEmailTask,    "EmailTask",            8000,  NULL, 1, NULL);

  // Attach interrupts
  attachInterrupt(IR_SENSOR_OUTSIDE_PIN, handleOutsideCarDetection, RISING);
  attachInterrupt(IR_SENSOR_INSIDE_PIN, handleInsideCarDetection, RISING);

  // Initialize Servo
  myServo.attach(SERVO_PIN);
  myServo.write(0);                                 // Initial position (closed)

  // Initialize RGB to indicate alarm inactive
  setupRGB(255, 0, 0);                              // BLUE: Alarm inactive

  // Initialize hardware timer for light sensor
  timer = timerBegin(0, 80, true);                          // Timer 0, prescaler 80 (1 µs per tick at 80 MHz)
  timerAttachInterrupt(timer, &readLightSensor, true);      // Attach interrupt
  timerAlarmWrite(timer, 100000, true);                     
  timerAlarmEnable(timer);                                  // Enable the timer

  // Connect to Wi-Fi
  WiFi.mode(WIFI_STA);
  WiFi.begin(ssid, password);
  Serial.println("Connecting to Wi-Fi...");
  while (WiFi.status() != WL_CONNECTED) {
    delay(1000);
    Serial.print(".");
  }
  Serial.println("\nWi-Fi connected.");
  Serial.printf("IP Address: %s\n", WiFi.localIP().toString().c_str());

  // Configure for the Date 
  configTime(0, 0, ntpServer);

  // Create the file to save the reports
  File file = SD.open("/AlarmReports.txt");
  if(!file) {
    Serial.println("File doesn't exist");
    Serial.println("Creating file...");
    writeFile(SD, "/AlarmReports.txt", "ALARM REPORTS ACTIVADED\n\nTime, LED OUT, LED IN, DOOR\r\n");
  }
  else {
    Serial.println("File already exists");  
  }
  file.close();

}

// Callback to turn the buzzer on and start the off timer
void buzzerOnCallback(TimerHandle_t xTimer) {
    digitalWrite(BUZZER_GPIO, HIGH);                      // Turn on the buzzer
    xTimerStart(buzzerOffTimer, 0);                       // Schedule to turn off in 1 second
}

// Callback to turn the buzzer off and start the on timer
void buzzerOffCallback(TimerHandle_t xTimer) {
    digitalWrite(BUZZER_GPIO, LOW);                       // Turn off the buzzer
    xTimerStart(buzzerOnTimer, 0);                        // Schedule to turn on in 1 second
}

// Callback to handle the 2-minute timer expiration
void buzzer2MinCallback(TimerHandle_t xTimer) { 
  Serial.println("END 2 MINUTES.");
  // Stop the buzzer and reset the state 
  xTimerStop(buzzerOnTimer, 0);               // Stop the on timer 
  xTimerStop(buzzerOffTimer, 0);              // Stop the off timer 
  digitalWrite(BUZZER_GPIO, LOW);             // Turn off the buzzer
}

// Setup RGB function
void setupRGB(int r, int g, int b) {
  digitalWrite(RGB_RED_GPIO, r);
  digitalWrite(RGB_GREEN_GPIO, g);
  digitalWrite(RGB_BLUE_GPIO, b);
}

// Control button task
void taskButton(void * Parameters) {
  ezButton buttonLed(BUTTON_PIN);                   // Initialize the button for the function
  buttonLed.setDebounceTime(DEBOUNCETIME);          // Set debounce time to avoid multiple triggers

  // Local variables
  unsigned long pressedTime = 0;                    // Variable to store the time when the button was pressed
  bool isPressing = false;                          // Flag to indicate if the button is currently being pressed
  bool isLongDetected = false;                      // Flag to indicate if a long press has been detected
  int buttonState = LOW;                            // Variable to store the current state of the button
  int alarm = 0;                                    // Variable for alarm state

  for (;;) {
    buttonLed.loop();

    if (buttonLed.isPressed()) {                    // Check if the button is currently pressed
      if (!isPressing) {                            // If this is the first detection of the press
        pressedTime = millis();                     // Record the time of the press
        isPressing = true;                          // Set the pressing flag to true
        isLongDetected = false;                     // Reset the long press detection flag
      }
    }

    if (buttonLed.isReleased()) {                             // Check if the button has been released
      isPressing = false;                                     // Reset the pressing flag
      unsigned long pressDuration = millis() - pressedTime;   // Calculate the duration of the press
      
      if (pressDuration < SHORT_PRESS_TIME) {                 // Verify if shortpress
        buttonState = !buttonState;                           // Toggle state of the button
        xQueueSend(queueButton, &buttonState, portMAX_DELAY); // Send status of button to queue
      }
      else if (pressDuration >= LONG_PRESS_TIME) {            // If the press duration is equal to or greater than the defined long press time
        alarm = !alarm;                                       // Toggle state of alarm
        xQueueSend(queueAlarm, &alarm, 0);                    // Send the state of alarm immediately
        if(alarm == 0){                                       // If alarm is 0 send the new intruder state of 0
          int intruder = 0;                                   // ...
          xQueueSend(queueIntruder, &intruder,0);             // ...
        }
      }
    }
    vTaskDelay(10 / portTICK_PERIOD_MS);                      // Delay prevents overloading
  }
}

// Control inside LED task
void taskInLED(void * Parameters) {
  int switchState;                                                    // Variable to hold the state of the switch
  
  for(;;) {
    if(xQueueReceive(queueSwitch, &switchState, portMAX_DELAY)) {     // Receive switch state from queue
      digitalWrite(LEDIN_GPIO, switchState);                          // Control the inside LED based on the received switch state
    }
  }
}

// Control switch task
void taskSwitch(void * Parameters) {
  ezButton switchLed(SWITCH_PIN);                                     // Initialize the button for the switch function
  switchLed.setDebounceTime(DEBOUNCETIME);                            // Set debounce time to prevent false triggering
  int switchState = LOW;                                              // Initialize switch state as LOW

  for(;;) {                             
    switchLed.loop();                                                 

    // Check the state of the switch    
    if(switchLed.isPressed() || switchLed.isReleased()){              // Activate switch when state changes           
      switchState = !switchState;                                     // Toggle with state of the LED
    }
    
    xQueueSend(queueSwitch, &switchState, portMAX_DELAY);             // Send current switch state to queue

    vTaskDelay(10 / portTICK_PERIOD_MS);                              // Delay prevents overloading
  }
}

// Task for Outside LED
void taskOutLED(void * Parameters) {
  int light;                                                      // Local variable for state of button

  for (;;) {

    if (xQueueReceive(lightSensorQueue, &light, portMAX_DELAY)){ // Waits for state of button
      if (light) {                                               // If button state true
        digitalWrite(LEDOUT_GPIO, HIGH);                         // Turns on LED
      } 
      else {                                                     // If button state false
        digitalWrite(LEDOUT_GPIO, LOW);                          // Turns off LED
      }
    }
    vTaskDelay(10 / portTICK_PERIOD_MS);                         // Delay prevents overloading
  }
}

// Task to control the magnetic sensor
void taskMagSensor(void * Parameters) {

  ezButton magnetBtn(MAG_GPIO);                                 // Initialize the button for the magnetic sensor input
  magnetBtn.setDebounceTime(DEBOUNCETIME);                      // Set debounce time for human-like reaction
  int intruder = 0;                                             // Variable for intruder state
  int magSensor = digitalRead(MAG_GPIO);                        // Read tinitial state of the magnetic sensor
  xQueueSend(queueMagSensor, &magSensor, 0);                    // Send initial value of Magnetic sensor
  xQueueSend(queueIntruder, &intruder, 0);                      // Send initial value of intruder

  for (;;) {
    magnetBtn.loop();

    if (magnetBtn.isPressed() || magnetBtn.isReleased()) {
      magSensor = magnetBtn.isPressed() ? LOW : HIGH;             // LOW for pressed, HIGH for released
      if(magSensor == HIGH){                                      // Check if Magnetic sensor high to activate intruder
        intruder = 1;                                             // ...
        xQueueSend(queueIntruder, &intruder, portMAX_DELAY);      // ...
      }
    }

    xQueueSend(queueMagSensor, &magSensor, portMAX_DELAY);        // Send the updated state of Magnetic sensor

    vTaskDelay(10 / portTICK_PERIOD_MS);                          // Delay prevents overloading
  }
}

// Task to control the alarm
void taskAlarm(void *Parameters) {

  int alarm = 0;                                              // Local variable for alarm
  int buzzer = 0;                                             // Local variable for buzzer
  int intruder = 0;                                           // Local variable for intruder
  int email = 0;

  xQueueReceive(queueAlarm, &alarm, 0);                       // Receive initial state of alarm
  xQueueReceive(queueIntruder, &intruder, 0);                 // Receive initial state of intruder

  for (;;) {

    if(alarm && intruder == 1){                               // Statement for both alarm and intruder being active
      setupRGB(0, 255, 0);                                    // Set RGB to red: intruder detected
      buzzer = 1;                                             // Activate buzzer
      xQueueSend(queueBuzzer, &buzzer, 0);                    // Send buzzer queue immediately
      xQueueReceive(queueAlarm, &alarm, portMAX_DELAY);       // Queue in block state expecting change in alarm
      xQueueSend(queueAlarm, &alarm, 0);                      // After receiving alarm state resend for report status
      xQueueReceive(queueIntruder, &intruder,0);              // Update state of intruder (shenanigans for report status)
      xQueueSend(queueIntruder, &intruder,0);                 // Resend intruder to queue for Report Status
      xQueueSend(queueEmail, &email, 0);
    }
    else if(alarm == 1 && intruder == 0){                     // Statement for alarm being active while no intruder detected
      setupRGB(0, 0, 255);                                    // Set RGB to green: alarm activated without intruder  
      buzzer = 0;                                             // Deactivate buzzer
      xQueueSend(queueBuzzer, &buzzer, 0);                    // Send buzzer queue immediately
      xQueueReceive(queueAlarm, &alarm, 0);                   // Update state of alarm (shenanigans for report status)
      xQueueSend(queueAlarm, &alarm,0);                       // Send updated alarm status
      xQueueReceive(queueIntruder, &intruder, portMAX_DELAY); // Queue in block state expecting change in intruder
      xQueueSend(queueIntruder, &intruder,0);                 // After receiving intruder state resend for report status

    }
    else {                                                    // Default status of both alarm and intruder being innactive
      setupRGB(255, 0, 0);                                    // Set RGB to blue: alarm inactive
      buzzer = 0;                                             // Deactivate buzzer
      xQueueSend(queueBuzzer, &buzzer, 0);                    // Send buzzer queue immediately
      xQueueReceive(queueAlarm, &alarm, portMAX_DELAY);       // Queue in block state expecting change in alarm     
      xQueueSend(queueAlarm, &alarm, 0);                      // After receiving alarm state resend for report status
    }
    
    vTaskDelay(10 / portTICK_PERIOD_MS);                      // Delay prevents overloading
  }
}

void taskBuzzer(void *Parameters) {
  int buzzer = 0;
  unsigned long startTime = 0;                                        // Variable to track the start time of the alarm

  for (;;) {
    if (xQueueReceive(queueBuzzer, &buzzer, portMAX_DELAY)) {  
      if (buzzer == 1) {
        
        // If the alarm started -> register the start time
        if (startTime == 0) {
          startTime = millis();                                       // Capture the start time when an intruder is detected
          xTimerStart(buzzer2MinTimer, 0);                            // Start the 2-minute timer
          Serial.println("Buzzer activated. Start time recorded.");
        }

        // Check if 2 mintues have passed
        unsigned long currentMillis = millis();
        unsigned long elapsedTime = currentMillis - startTime;

        if (elapsedTime < 120000) {                                   // 120000 ms = 2 minutes
          // Start the on/off timer for the buzzer if they are inactive
          if (xTimerIsTimerActive(buzzerOnTimer) == pdFALSE && xTimerIsTimerActive(buzzerOffTimer) == pdFALSE) {
            xTimerStart(buzzerOnTimer, 0);  // Start the on/off cycle
          }
        } 
        else {
          // Time expired: reset the alarm and buzzer state
          buzzer = 0;                           // Stop the buzzer
          startTime = 0;                        // Reset the start time for the next trigger
          xTimerStop(buzzerOnTimer, 0);         // Stop the on timer
          xTimerStop(buzzerOffTimer, 0);        // Stop the off timer
          digitalWrite(BUZZER_GPIO, LOW);       // Turn off the buzzer
        }

      } 
      else {
        // If the buzzer is not active, ensure it is turned off
        xTimerStop(buzzerOnTimer, 0);             // Stop the on timer
        xTimerStop(buzzerOffTimer, 0);            // Stop the off timer
        digitalWrite(BUZZER_GPIO, LOW);           // Ensure the buzzer is off
        startTime = 0;                            // Reset the start time if the alarm is deactivated
        xTimerStop(buzzer2MinTimer, 0);           // Stop the 2-minute timer
      }
    }
    vTaskDelay(10 / portTICK_PERIOD_MS);
  }
}

// Task for light sensor
void IRAM_ATTR readLightSensor() {
  static int prevLightValue = 0;                             // Value that holds after iteration for debouncing
  const int lightThreshold = 2000;                           // Threshold for light intensity
  int lightValue = analogRead(LIGHT_SENSOR_PIN);             // Read sensor value
  
  if (abs(lightValue - prevLightValue) > DEBOUNCETIME) {     // If value over debounce value, data wont go through queue
    bool lightLow = (lightValue < lightThreshold);           // Check if light value is below threshold
    xQueueSendFromISR(lightSensorQueue, &lightLow, NULL);    // Send data to ISR queue of light sensor
    prevLightValue = lightValue;                             // Update to the new previous state
  }
}

void taskServoControl(void * parameter) {
  bool garageDoorOpen = false;                                        // Local variable for 
  bool carInside = false;                                             // Local variable for
  int variableGRG = 0;

  for (;;) {
    if (xQueueReceive(carStateQueue, &carInside, portMAX_DELAY)){     // 
      if (carInside && garageDoorOpen) {                              //
        myServo.write(0);                                             //
        garageDoorOpen = false;                                       //
        variableGRG = 0;
      }
      else if (!carInside && !garageDoorOpen) {                       //
        myServo.write(180);                                            //
        garageDoorOpen = true;                                        //
        variableGRG = 1;
      }
      xQueueSend(queueGRGST, &variableGRG, 0);
    }
    vTaskDelay(10 / portTICK_PERIOD_MS);                              // Delay prevents overloading
  }
}

// Manual control of the servo via button
void taskManualControl(void * parameter) {                              
  int buttonPressed = 0;                                                //

  for (;;) {
    if (xQueueReceive(queueButton, &buttonPressed, portMAX_DELAY)){     //
      static bool servoOpen = false;                                    //
      myServo.write(servoOpen ? 0 : 180);                               //
      servoOpen = !servoOpen;                                           //
      xQueueSend(queueGRGST, &buttonPressed, 0);
    }
  }
}

// Sensor input and car detection
void taskSensorControl(void * parameter) {

  int carEvent;                                               // Local variable

  for (;;) {
    if (xQueueReceive(carQueue, &carEvent, portMAX_DELAY)){   // 
      bool carInside = (carEvent == 2);                       //
      xQueueSend(carStateQueue, &carInside, 0);               //
    }
    vTaskDelay(10 / portTICK_PERIOD_MS);                      // Delay prevents overloading
  }
}

void reportOLED(void * Parameters){

  unsigned long previousMillis = 0;                            // Local Variable for calculating time
  int magSensorState = 0;                                      // Local Variable to hold the state of the magnetic sensor
  const long interval = 1000;                                  // Interval for status reporting
  int alarm = 0;                                               // Local Variable for alarm status
  int intruder = 0;                                            // Local Variable for intruder status
  int variableGRGST = 0;
  unsigned long currentMillis = 0;

  for (;;) {
    if (xSemaphoreTake(i2cMutex, portMAX_DELAY) == pdTRUE) {
      currentMillis = millis();                                   // Get the current time in milliseconds
      
      xQueueReceive(queueAlarm, &alarm, 0);                       // Receive status of: alarm ... 
      xQueueReceive(queueIntruder, &intruder, 0);                 // ... intruder
      xQueueReceive(queueMagSensor, &magSensorState, 0);          // ... Magnetic sensor
      xQueueReceive(queueGRGST, &variableGRGST, 0);

      // Check if the time interval has elapsed
      if (currentMillis - previousMillis >= interval) {           
        previousMillis = currentMillis;                           // Update the last reported time

        // Printing of all the values
        oled.clearDisplay();
        oled.setTextSize(1);
        oled.setTextColor(WHITE);   
        oled.setCursor(0,0);       
        oled.println("REPORT STATUS");
        oled.setCursor(0,10);       
        oled.println("ALARM ACTIVE:");
        oled.setCursor(80,10);             
        oled.println(alarm == 1 ? "ACTIVE" : "INACTIVE");
        oled.setCursor(0,20);             
        oled.println("DOOR OPEN:");
        oled.setCursor(80,20);             
        oled.println(magSensorState == LOW ? "CLOSED" : "OPEN");
        oled.setCursor(0,30);             
        oled.println("Intruder in?:");
        oled.setCursor(80,30);             
        oled.println(intruder ? "YES" : "NO");
        oled.setCursor(0,40);             
        oled.println("Garage open?:");
        oled.setCursor(80,40);             
        oled.println(variableGRGST == LOW ? "CLOSED" : "OPEN");
        oled.display();
      }
    // Release the mutex
      xSemaphoreGive(i2cMutex);
    }
    vTaskDelay(10 / portTICK_PERIOD_MS);      // Delay before the next status report
  }
}

void taskReadTemperature(void * parameter) {
  float temp;
  for (;;) {
    if (xSemaphoreTake(i2cMutex, portMAX_DELAY) == pdTRUE) {
    temp = sht31.readTemperature();
    if (!isnan(temp)) {
      xQueueSend(tempQueue, &temp, portMAX_DELAY);
    }
    // Release the mutex
      xSemaphoreGive(i2cMutex);
    }
    vTaskDelay(pdMS_TO_TICKS(5000)); // Read every 5 seconds
  }
}

void taskReadHumidity(void * parameter) {
  float hum;
  for (;;) {
    if (xSemaphoreTake(i2cMutex, portMAX_DELAY) == pdTRUE) {
    hum = sht31.readHumidity();
    if (!isnan(hum)) {
      xQueueSend(humQueue, &hum, portMAX_DELAY);
    } 
    // Release the mutex
      xSemaphoreGive(i2cMutex);
    }
    vTaskDelay(pdMS_TO_TICKS(5000)); // Read every 5 seconds
  }
}

void taskDisplayLCD(void * parameter) {
  float temp = NAN;
  float hum = NAN;

  for (;;) {

    // Acquire the mutex
    if (xSemaphoreTake(i2cMutex, portMAX_DELAY) == pdTRUE) {

      // Check for new temperature value
      if (xQueueReceive(tempQueue, &temp, pdMS_TO_TICKS(1000))) {
        // Value received successfully
      }

      // Check for new humidity value
      if (xQueueReceive(humQueue, &hum, pdMS_TO_TICKS(1000))) {
        // Value received successfully
      }

      // Update the LCD
      lcd.clear();
      lcd.setCursor(0, 0);
      if (!isnan(temp)) {
        lcd.printf("Temp: %.1f C", temp);
      }

      lcd.setCursor(0, 1);
      if (!isnan(hum)) {
        lcd.printf("Hum: %.1f %%", hum);
      }

      // Release the mutex
      xSemaphoreGive(i2cMutex);
    }

    vTaskDelay(pdMS_TO_TICKS(10000)); // Update display every second
  }
}

void taskSD(void *Parameters) {
  int intruder = 0;          // New Intruder State
  int lastIntruder = 0;      // Previous Intruder State
  unsigned long epochTime;   // Save the actual time

  // Write the states in the SD if an intruder is detected
  for (;;) {
    if (xQueueReceive(queueIntruder, &intruder, portMAX_DELAY)) {
      if (intruder == 1 && intruder != lastIntruder) {
        // Capture the state of the Leds and door
        int stateInLED = digitalRead(LEDIN_GPIO);
        int stateOutLED = digitalRead(LEDOUT_GPIO);
        int magSensor = digitalRead(MAG_GPIO);
        epochTime = getTime();

        // Change the value of the variables to be more understandable
        String stateInLEDStr = (stateInLED == 0) ? "OFF." : "ON.";
        String stateOutLEDStr = (stateOutLED == 0) ? "OFF." : "ON.";
        String magSensorStr = (magSensor == 0) ? "CLOSED." : "OPEN.";

        // Create the data message
        String dataMessage = String(epochTime);
        dataMessage += ",";
        dataMessage += stateInLEDStr; 
        dataMessage += ",";
        dataMessage += stateOutLEDStr; 
        dataMessage += ",";
        dataMessage += magSensorStr;  
        dataMessage += "\n";  

        Serial.print("Saving data: ");
        Serial.println(dataMessage);

        // Append the data to the file
        appendFile(SD, "/AlarmReports.txt", dataMessage.c_str());
        // Change the state of the intruder
        lastIntruder = intruder;
      }
    }
    vTaskDelay(100 / portTICK_PERIOD_MS);
  }
}

// Get the real time with an API
unsigned long getTime() {
  time_t now;
  struct tm timeinfo;
  if (!getLocalTime(&timeinfo)) {
    //Serial.println("Failed to obtain time");
    return(0);
  }
  time(&now);
  return now;
}

// Initialice the SD Card
void initSDCard() {
  if (!SD.begin()) {
    Serial.println("Card Mount Failed");
    return;
  }
  uint8_t cardType = SD.cardType();
  if (cardType == CARD_NONE) {
    Serial.println("No SD card attached");
    return;
  }
  Serial.print("SD Card Type: ");
  if (cardType == CARD_MMC) {
    Serial.println("MMC");
  } else if (cardType == CARD_SD) {
    Serial.println("SDSC");
  } else if (cardType == CARD_SDHC) {
    Serial.println("SDHC");
  } else {
    Serial.println("UNKNOWN");
  }
  uint64_t cardSize = SD.cardSize() / (1024 * 1024);
  Serial.printf("SD Card Size: %lluMB\n", cardSize);
}

// Write a File
void writeFile(fs::FS &fs, const char *path, const char *message) {
  Serial.printf("Writing file: %s\n", path);
  File file = fs.open(path, FILE_WRITE);
  if (!file) {
    Serial.println("Failed to open file for writing");
    return;
  }
  if (file.print(message)) {
    Serial.println("File written");
  } else {
    Serial.println("Write failed");
  }
  file.close();
}

// Add values to a File
void appendFile(fs::FS &fs, const char *path, const char *message) {
  Serial.printf("Appending to file: %s\n", path);
  File file = fs.open(path, FILE_APPEND);
  if (!file) {
    Serial.println("Failed to open file for appending");
    return;
  }
  if (file.print(message)) {
    Serial.println("Message appended");
  } else {
    Serial.println("Append failed");
  }
  file.close();
}

void sendEmailTask(void* param) {
  int email = 0;
  for (;;) {

    xQueueReceive(queueEmail, &email, portMAX_DELAY);

    // SMTP session configuration
    ESP_Mail_Session session;
    session.server.host_name = smtpServer;
    session.server.port = smtpPort;
    session.login.email = emailUser;
    session.login.password = emailPassword;

    // Email message configuration
    SMTP_Message message;
    message.sender.name = "Intruder Report";                                      // Sender's name
    message.sender.email = emailUser;                                             // Sender's email
    message.subject = "Intruder Detected !!!";                                    // Email subject
    message.addRecipient("Recipient", recipientEmail);                            // Recipient's email
    message.text.content = "Please call 911, intruder detected !!!!!!!!";         // Email body

    // Send email and handle result
    if (!smtp.connect(&session)) {
      Serial.printf("Failed to connect to SMTP server. Error: %s\n", smtp.errorReason().c_str());
    } 
    else {
      if (!MailClient.sendMail(&smtp, &message)) {
        Serial.printf("Error sending email: %s\n", smtp.errorReason().c_str());
      } 
      else {
        Serial.println("Email sent successfully!");
      }
    }

    // Close the SMTP session
    smtp.closeSession();

    // Delay before sending the next email
    vTaskDelay(pdMS_TO_TICKS(30000)); // 30 seconds
  }
}

void loop() {
  // loop() is empty since tasks do all the job
}