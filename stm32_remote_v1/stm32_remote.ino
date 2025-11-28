/*
 * STM32F103C8T6 (Blue Pill) Drone Remote Controller v2.0
 * NO DISPLAY VERSION - Debug via Serial Monitor
 * 
 * This version focuses on getting the core functionality working first.
 * Display can be added later once everything else is verified.
 */

#include <SPI.h>
#include <RF24.h>

// ============================================================================
// PIN DEFINITIONS
// ============================================================================

// ADC Pins (12-bit: 0-4095)
#define YAW_PIN PA0
#define THROTTLE_PIN PA1
#define ROLL_PIN PA2
#define PITCH_PIN PA3
#define BATTERY_PIN PA4

// nRF24L01+ on SPI2 (ALTERNATIVE - if SPI1 doesn't work)
// Uncomment these and comment out SPI1 pins to try SPI2:
/*
#define CE_PIN PB0
#define CSN_PIN PB1
// SPI2: PB13=SCK, PB14=MISO, PB15=MOSI
*/

// nRF24L01+ on SPI1 (DEFAULT)
#define CE_PIN PB0
#define CSN_PIN PB1
// SPI1: PA5=SCK, PA6=MISO, PA7=MOSI

// Digital I/O
#define ARM_SWITCH_PIN PA9
#define MODE_SWITCH_PIN PA10
#define SIM_SWITCH_PIN PA15
#define BUZZER_PIN PB8
#define LED_PIN PC13

// ============================================================================
// HARDWARE OBJECTS
// ============================================================================

// Use default SPI (not SPI_1) - this is what works!
// Default SPI on Blue Pill uses: PA5=SCK, PA6=MISO, PA7=MOSI

RF24 radio(CE_PIN, CSN_PIN);
const byte address[6] = "DRONE";

// ============================================================================
// DATA STRUCTURES
// ============================================================================

struct ControlData {
  uint16_t throttle;
  uint16_t roll;
  uint16_t pitch;
  uint16_t yaw;
  uint8_t armSwitch;
  uint8_t mode;
  uint8_t checksum;
} __attribute__((packed));

ControlData controlData;

struct JoystickCal {
  int minVal = 100;
  int centerVal = 2048;
  int maxVal = 3900;
  int deadzone = 150;
};

JoystickCal throttleCal, rollCal, pitchCal, yawCal;

// ============================================================================
// GLOBAL VARIABLES
// ============================================================================

bool simulatorMode = false;
unsigned long lastTransmission = 0;
unsigned long lastPrintTime = 0;
unsigned long transmissionCount = 0;
unsigned long failedTransmissions = 0;
bool transmissionOK = true;
float batteryVoltage = 0;

// ============================================================================
// SETUP
// ============================================================================

void setup() {
  // IMPORTANT: Wait for USB Serial
  Serial.begin(115200);
  delay(2000);  // Give time for Serial to initialize
  
  // Blink LED to show we're alive
  pinMode(LED_PIN, OUTPUT);
  for (int i = 0; i < 5; i++) {
    digitalWrite(LED_PIN, LOW);
    delay(100);
    digitalWrite(LED_PIN, HIGH);
    delay(100);
  }
  
  Serial.println("\n\n\n");
  Serial.println("======================================");
  Serial.println("STM32 Blue Pill Drone Remote v2.0");
  Serial.println("======================================");
  Serial.println();
  
  analogReadResolution(12);
  
  Serial.println("[1/5] Initializing pins...");
  initializePins();
  
  Serial.println("[2/5] Checking simulator mode...");
  checkSimulatorMode();
  
  if (!simulatorMode) {
    Serial.println("[3/5] Initializing radio...");
    initializeRadio();
  } else {
    Serial.println("[3/5] Simulator mode - MSP protocol");
  }
  
  Serial.println("[4/5] Calibrating joysticks...");
  calibrateJoysticks();
  
  Serial.println("[5/5] Initializing control data...");
  initializeControlData();
  
  Serial.println();
  Serial.println("======================================");
  Serial.println("        CONTROLLER READY!");
  Serial.println("======================================");
  Serial.print("Mode: ");
  Serial.println(simulatorMode ? "SIMULATOR (MSP)" : "RADIO (nRF24)");
  Serial.print("ControlData size: ");
  Serial.print(sizeof(ControlData));
  Serial.println(" bytes");
  Serial.println();
  Serial.println("Commands: help, status, calibrate");
  Serial.println("======================================\n");
  
  // Success beeps
  pinMode(BUZZER_PIN, OUTPUT);
  for (int i = 0; i < 3; i++) {
    tone(BUZZER_PIN, 1000 + i * 500);
    delay(200);
    noTone(BUZZER_PIN);
    delay(100);
  }
}

// ============================================================================
// MAIN LOOP
// ============================================================================

void loop() {
  readInputs();
  
  // Transmit at 50Hz
  if (millis() - lastTransmission >= 20) {
    transmitData();
    lastTransmission = millis();
  }
  
  // Print status every 500ms
  if (millis() - lastPrintTime >= 500) {
    printLiveStatus();
    lastPrintTime = millis();
  }
  
  // Handle serial commands
  if (Serial.available()) {
    handleSerialCommands();
  }
  
  // Blink LED when transmitting
  static unsigned long lastBlink = 0;
  if (millis() - lastBlink > 100) {
    digitalWrite(LED_PIN, transmissionOK ? LOW : HIGH);
    lastBlink = millis();
  }
}

// ============================================================================
// INITIALIZATION
// ============================================================================

void initializePins() {
  pinMode(YAW_PIN, INPUT_ANALOG);
  pinMode(THROTTLE_PIN, INPUT_ANALOG);
  pinMode(ROLL_PIN, INPUT_ANALOG);
  pinMode(PITCH_PIN, INPUT_ANALOG);
  pinMode(BATTERY_PIN, INPUT_ANALOG);
  
  pinMode(ARM_SWITCH_PIN, INPUT_PULLUP);
  pinMode(MODE_SWITCH_PIN, INPUT_PULLUP);
  pinMode(SIM_SWITCH_PIN, INPUT_PULLUP);
  
  pinMode(BUZZER_PIN, OUTPUT);
  pinMode(LED_PIN, OUTPUT);
  
  digitalWrite(BUZZER_PIN, LOW);
  digitalWrite(LED_PIN, HIGH);
  
  Serial.println("  ✓ Pins configured");
}

void checkSimulatorMode() {
  simulatorMode = (digitalRead(SIM_SWITCH_PIN) == LOW);
  
  if (simulatorMode) {
    Serial.println("  ✓ SIMULATOR MODE");
    Serial.println("    - USB Serial MSP protocol");
  } else {
    Serial.println("  ✓ RADIO MODE");
    Serial.println("    - nRF24L01+ transmitter");
  }
}

void initializeRadio() {
  Serial.println("  Initializing nRF24L01+ (standard module)...");
  
  // Simple initialization - use default SPI (no parameter!)
  if (!radio.begin()) {
    Serial.println("  ✗ Radio init failed");
    Serial.println("  Check wiring and power");
    Serial.println("  Continuing in simulator mode...");
    simulatorMode = true;
    
    for (int i = 0; i < 3; i++) {
      tone(BUZZER_PIN, 2000);
      delay(100);
      noTone(BUZZER_PIN);
      delay(100);
    }
    return;
  }
  
  // Configure for standard nRF24L01+
  radio.setPALevel(RF24_PA_MAX);       // You can use MAX with standard module
  radio.setDataRate(RF24_250KBPS);     // 250kbps works fine
  radio.setChannel(76);
  radio.setRetries(5, 5);
  radio.openWritingPipe(address);
  radio.stopListening();
  
  Serial.println("  ✓ Radio initialized!");
  Serial.print("    Channel: ");
  Serial.println(radio.getChannel());
  Serial.print("    Data Rate: ");
  Serial.println(radio.getDataRate());
  Serial.print("    PA Level: ");
  Serial.println(radio.getPALevel());
  Serial.println();
  
  // Success beeps
  for (int i = 0; i < 2; i++) {
    tone(BUZZER_PIN, 1500);
    delay(100);
    noTone(BUZZER_PIN);
    delay(100);
  }
}

void calibrateJoysticks() {
  Serial.println("  Starting calibration...");
  Serial.println("  CENTER all sticks!");
  Serial.println("  Move THROTTLE to MINIMUM!");
  Serial.println();
  
  // Countdown
  for (int i = 3; i > 0; i--) {
    Serial.print("  ");
    Serial.println(i);
    tone(BUZZER_PIN, 1000);
    delay(100);
    noTone(BUZZER_PIN);
    delay(900);
  }
  
  // Read center positions
  long throttleSum = 0, rollSum = 0, pitchSum = 0, yawSum = 0;
  const int samples = 100;
  
  Serial.println("  Reading center positions...");
  for (int i = 0; i < samples; i++) {
    throttleSum += analogRead(THROTTLE_PIN);
    rollSum += analogRead(ROLL_PIN);
    pitchSum += analogRead(PITCH_PIN);
    yawSum += analogRead(YAW_PIN);
    delay(10);
  }
  
  throttleCal.minVal = throttleSum / samples;
  rollCal.centerVal = rollSum / samples;
  pitchCal.centerVal = pitchSum / samples;
  yawCal.centerVal = yawSum / samples;
  
  Serial.println("  ✓ Center recorded!");
  Serial.println();
  Serial.println("  Now move ALL sticks to FULL RANGE!");
  Serial.println("  You have 5 seconds...");
  
  // Find min/max
  rollCal.minVal = rollCal.centerVal;
  rollCal.maxVal = rollCal.centerVal;
  pitchCal.minVal = pitchCal.centerVal;
  pitchCal.maxVal = pitchCal.centerVal;
  yawCal.minVal = yawCal.centerVal;
  yawCal.maxVal = yawCal.centerVal;
  throttleCal.maxVal = throttleCal.minVal;
  
  unsigned long calibStart = millis();
  while (millis() - calibStart < 5000) {
    int t = analogRead(THROTTLE_PIN);
    int r = analogRead(ROLL_PIN);
    int p = analogRead(PITCH_PIN);
    int y = analogRead(YAW_PIN);
    
    if (t > throttleCal.maxVal) throttleCal.maxVal = t;
    if (r < rollCal.minVal) rollCal.minVal = r;
    if (r > rollCal.maxVal) rollCal.maxVal = r;
    if (p < pitchCal.minVal) pitchCal.minVal = p;
    if (p > pitchCal.maxVal) pitchCal.maxVal = p;
    if (y < yawCal.minVal) yawCal.minVal = y;
    if (y > yawCal.maxVal) yawCal.maxVal = y;
    
    delay(20);
  }
  
  Serial.println("  ✓ Calibration complete!");
  Serial.print("    Throttle: ");
  Serial.print(throttleCal.minVal);
  Serial.print(" - ");
  Serial.println(throttleCal.maxVal);
  Serial.print("    Roll: ");
  Serial.print(rollCal.minVal);
  Serial.print(" - ");
  Serial.println(rollCal.maxVal);
  
  tone(BUZZER_PIN, 2000);
  delay(300);
  noTone(BUZZER_PIN);
}

void initializeControlData() {
  controlData.throttle = 1000;
  controlData.roll = 1500;
  controlData.pitch = 1500;
  controlData.yaw = 1500;
  controlData.armSwitch = 0;
  controlData.mode = 0;
  controlData.checksum = 0;
  Serial.println("  ✓ Control data initialized");
}

// ============================================================================
// INPUT READING
// ============================================================================

void readInputs() {
  int throttleRaw = analogRead(THROTTLE_PIN);
  int rollRaw = analogRead(ROLL_PIN);
  int pitchRaw = analogRead(PITCH_PIN);
  int yawRaw = analogRead(YAW_PIN);
  int batteryRaw = analogRead(BATTERY_PIN);
  
  controlData.throttle = mapWithDeadzone(throttleRaw, throttleCal, false);
  controlData.roll = mapWithDeadzone(rollRaw, rollCal, true);
  controlData.pitch = mapWithDeadzone(pitchRaw, pitchCal, true);
  controlData.yaw = mapWithDeadzone(yawRaw, yawCal, true);
  
  static unsigned long lastSwitchRead = 0;
  if (millis() - lastSwitchRead > 50) {
    controlData.armSwitch = (digitalRead(ARM_SWITCH_PIN) == LOW) ? 1 : 0;
    controlData.mode = (digitalRead(MODE_SWITCH_PIN) == LOW) ? 1 : 0;
    lastSwitchRead = millis();
  }
  
  batteryVoltage = (batteryRaw * 3.3 / 4095.0) * 4.03;
  controlData.checksum = calculateChecksum((uint8_t*)&controlData, sizeof(controlData) - 1);
}

int mapWithDeadzone(int value, JoystickCal cal, bool useCenter) {
  value = constrain(value, cal.minVal, cal.maxVal);
  
  if (useCenter) {
    if (abs(value - cal.centerVal) < cal.deadzone) {
      return 1500;
    }
    
    if (value < cal.centerVal) {
      return map(value, cal.minVal, cal.centerVal - cal.deadzone, 1000, 1500);
    } else {
      return map(value, cal.centerVal + cal.deadzone, cal.maxVal, 1500, 2000);
    }
  } else {
    return map(value, cal.minVal, cal.maxVal, 1000, 2000);
  }
}

uint8_t calculateChecksum(uint8_t* data, size_t length) {
  uint8_t checksum = 0;
  for (size_t i = 0; i < length; i++) {
    checksum ^= data[i];
  }
  return checksum;
}

// ============================================================================
// DATA TRANSMISSION
// ============================================================================

void transmitData() {
  static bool lastSimMode = simulatorMode;
  simulatorMode = (digitalRead(SIM_SWITCH_PIN) == LOW);
  
  if (simulatorMode != lastSimMode) {
    Serial.print("\n*** MODE CHANGED: ");
    Serial.println(simulatorMode ? "SIMULATOR" : "RADIO");
    lastSimMode = simulatorMode;
  }
  
  if (simulatorMode) {
    sendMSPData();
    transmissionOK = true;
  } else {
    transmissionCount++;
    bool result = radio.write(&controlData, sizeof(ControlData));
    
    if (result) {
      transmissionOK = true;
    } else {
      transmissionOK = false;
      failedTransmissions++;
    }
  }
}

void sendMSPData() {
  uint8_t buffer[22];
  
  buffer[0] = '$';
  buffer[1] = 'M';
  buffer[2] = '<';
  buffer[3] = 16;
  buffer[4] = 200;
  
  uint16_t channels[8] = {
    controlData.roll,
    controlData.pitch,
    controlData.throttle,
    controlData.yaw,
    controlData.armSwitch ? 2000 : 1000,
    controlData.mode ? 2000 : 1000,
    1500,
    1500
  };
  
  for (int i = 0; i < 8; i++) {
    buffer[5 + i*2] = channels[i] & 0xFF;
    buffer[6 + i*2] = (channels[i] >> 8) & 0xFF;
  }
  
  uint8_t checksum = buffer[3] ^ buffer[4];
  for (int i = 5; i < 21; i++) {
    checksum ^= buffer[i];
  }
  buffer[21] = checksum;
  
  Serial.write(buffer, 22);
}

// ============================================================================
// STATUS DISPLAY
// ============================================================================

void printLiveStatus() {
  Serial.print("T:");
  Serial.print(controlData.throttle);
  Serial.print(" R:");
  Serial.print(controlData.roll);
  Serial.print(" P:");
  Serial.print(controlData.pitch);
  Serial.print(" Y:");
  Serial.print(controlData.yaw);
  Serial.print(" | ARM:");
  Serial.print(controlData.armSwitch ? "ON" : "OFF");
  Serial.print(" MODE:");
  Serial.print(controlData.mode ? "ACRO" : "STAB");
  Serial.print(" | BAT:");
  Serial.print(batteryVoltage, 1);
  Serial.print("V | TX:");
  Serial.println(transmissionOK ? "OK" : "FAIL");
}

// ============================================================================
// SERIAL COMMANDS
// ============================================================================

void handleSerialCommands() {
  String command = Serial.readStringUntil('\n');
  command.trim();
  command.toLowerCase();
  
  if (command == "help") {
    printHelp();
  } else if (command == "status") {
    printDetailedStatus();
  } else if (command == "calibrate") {
    calibrateJoysticks();
  } else if (command == "test") {
    testAllInputs();
  }
}

void printHelp() {
  Serial.println("\n=== COMMANDS ===");
  Serial.println("help      - Show this help");
  Serial.println("status    - Detailed status");
  Serial.println("calibrate - Recalibrate joysticks");
  Serial.println("test      - Test all inputs");
  Serial.println("================\n");
}

void printDetailedStatus() {
  Serial.println("\n======================================");
  Serial.println("         DETAILED STATUS");
  Serial.println("======================================");
  Serial.print("Mode: ");
  Serial.println(simulatorMode ? "SIMULATOR" : "RADIO");
  Serial.println();
  
  Serial.println("--- Channels ---");
  Serial.print("Throttle: ");
  Serial.println(controlData.throttle);
  Serial.print("Roll:     ");
  Serial.println(controlData.roll);
  Serial.print("Pitch:    ");
  Serial.println(controlData.pitch);
  Serial.print("Yaw:      ");
  Serial.println(controlData.yaw);
  Serial.println();
  
  Serial.println("--- Switches ---");
  Serial.print("ARM:  ");
  Serial.println(controlData.armSwitch ? "ARMED" : "DISARMED");
  Serial.print("MODE: ");
  Serial.println(controlData.mode ? "ACRO" : "STABILIZE");
  Serial.println();
  
  Serial.println("--- Battery ---");
  Serial.print("Voltage: ");
  Serial.print(batteryVoltage);
  Serial.println("V");
  Serial.println();
  
  if (!simulatorMode) {
    Serial.println("--- Radio Stats ---");
    Serial.print("Transmissions: ");
    Serial.println(transmissionCount);
    Serial.print("Failed: ");
    Serial.println(failedTransmissions);
    if (transmissionCount > 0) {
      float successRate = ((float)(transmissionCount - failedTransmissions) / transmissionCount) * 100;
      Serial.print("Success rate: ");
      Serial.print(successRate);
      Serial.println("%");
    }
  }
  Serial.println("======================================\n");
}

void testAllInputs() {
  Serial.println("\n=== TESTING INPUTS ===");
  Serial.println("Reading RAW ADC values...\n");
  
  for (int i = 0; i < 10; i++) {
    Serial.print("YAW:");
    Serial.print(analogRead(YAW_PIN));
    Serial.print(" THR:");
    Serial.print(analogRead(THROTTLE_PIN));
    Serial.print(" ROL:");
    Serial.print(analogRead(ROLL_PIN));
    Serial.print(" PIT:");
    Serial.print(analogRead(PITCH_PIN));
    Serial.print(" BAT:");
    Serial.println(analogRead(BATTERY_PIN));
    delay(200);
  }
  
  Serial.println("\nSwitch status:");
  Serial.print("ARM: ");
  Serial.println(digitalRead(ARM_SWITCH_PIN) == LOW ? "ACTIVE" : "INACTIVE");
  Serial.print("MODE: ");
  Serial.println(digitalRead(MODE_SWITCH_PIN) == LOW ? "ACTIVE" : "INACTIVE");
  Serial.print("SIM: ");
  Serial.println(digitalRead(SIM_SWITCH_PIN) == LOW ? "ACTIVE" : "INACTIVE");
  Serial.println("======================\n");
}