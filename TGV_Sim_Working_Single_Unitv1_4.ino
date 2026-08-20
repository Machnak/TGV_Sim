#include <Wire.h>
#include <Adafruit_MCP4725.h>

//Code is for direct connection using 5V from TGV P3.  Lets See.


Adafruit_MCP4725 dac;

// --- HARDWARE PIN DEFINITIONS (ESP32-C3) ---
const int SDA_PIN = 6;        // I2C Data Pin (D4)
const int SCL_PIN = 7;        // I2C Clock Pin (D5)
const int openMotorPin = 2;   // Optocoupler 1 Output (LOW when ECU drives Open)
const int closeMotorPin = 3;  // Optocoupler 2 Output (LOW when ECU drives Close)

// --- I2C ADDRESS SELECTION ---
// 0x60: A0 connected to GND (e.g. Board #1)
// 0x61: A0 connected to VDD / Floating (e.g. Board #2)
#define DAC_I2C_ADDR 0x61
//#define DAC_I2C_ADDR 0x60

// --- DATALOG MATCHED CALIBRATION MATRIX ---
const float DAC_VDD = 5.0f;   // System reference supply voltage for telemetry calculations
const int closedValue = 442;  // ~0.540V (Cold Start / Low Load)
const int openValue = 3636;   // ~4.440V (Warm Idle / High Load / WOT)

// Sweep Step Sizes (4ms loop interval)
const int stepOpen = 111;     // +111 steps = ~116ms sweep time (0.54V -> 4.44V)
const int stepClose = -139;   // -139 steps = ~92ms sweep time  (4.44V -> 0.54V)

// Default startup resting state: WARM ENGINE OPEN (3636 / 4.44V)
int currentValue = openValue;
int targetValue = openValue;
static String lastActiveDirection = "HELD_OPEN";

// Non-blocking Timing Variables
unsigned long lastDacUpdate = 0;
unsigned long lastLogTime = 0;

const unsigned long dacInterval = 4;    // 4ms clock execution loop
const unsigned long logInterval = 500;  // Telemetry output every 500ms

void sendLine(String msg) {
  Serial.println(msg);
}

void setup() {
  Serial.begin(115200);
  delay(1000);  // Allow power rails to stabilize

  Serial.println("\n--- TGV Simulator Initializing ---");

  // Initialize I2C Bus
  Wire.begin(SDA_PIN, SCL_PIN);
  Wire.setClock(100000);  // Standard 100kHz I2C speed for signal stability

  // Optocoupler inputs with internal pullups (Pulled LOW by active optocoupler)
  pinMode(openMotorPin, INPUT_PULLUP);
  pinMode(closeMotorPin, INPUT_PULLUP);

  Serial.print("Probing I2C bus for MCP4725 DAC at address 0x");
  Serial.println(DAC_I2C_ADDR, HEX);

  if (dac.begin(DAC_I2C_ADDR)) {
    sendLine("=========================================");
    sendLine("=== 2018 STI DYNAMIC TGV SIMULATOR     ===");
    sendLine("Status: MCP4725 Connected Online          ");
    sendLine("=========================================");

    // Force DAC to 4.44V OPEN state immediately at boot
    dac.setVoltage(openValue, false);
    Serial.println("System Ready. Monitoring Optocoupler Inputs...");
  } else {
    Serial.println("ERROR: MCP4725 DAC not found on I2C bus! Check power and SDA/SCL lines.");
    while (1) {
      delay(1000);  // Lock execution if DAC hardware fails
    }
  }
}

void loop() {
  unsigned long currentMillis = millis();

  // Read optocoupler transistor states (LOW = Active signal from car)
  bool ecuDrivingOpen = digitalRead(openMotorPin) == LOW;
  bool ecuDrivingClose = digitalRead(closeMotorPin) == LOW;

  // --- STATE MACHINE & DIRECTION LATCH ---
  if (ecuDrivingOpen && !ecuDrivingClose) {
    targetValue = openValue;  // Target 3636 (~4.44V)
    lastActiveDirection = "MOVING_OPEN";
  } else if (ecuDrivingClose && !ecuDrivingOpen) {
    targetValue = closedValue;  // Target 442 (~0.54V)
    lastActiveDirection = "MOVING_CLOSE";
  } else if (ecuDrivingOpen && ecuDrivingClose) {
    // Noise/Transient Guard: both signals active simultaneously; retain current target
  } else if (!ecuDrivingOpen && !ecuDrivingClose) {
    // LATCH CORE: Preserve target when motor driver pulses stop mid-transit or hold position
    if (lastActiveDirection == "MOVING_OPEN" || lastActiveDirection == "HELD_OPEN") {
      targetValue = openValue;  // Keep destination locked at 4.44V
      lastActiveDirection = "HELD_OPEN";
    } else if (lastActiveDirection == "MOVING_CLOSE" || lastActiveDirection == "HELD_CLOSED") {
      targetValue = closedValue;  // Keep destination locked at 0.54V
      lastActiveDirection = "HELD_CLOSED";
    }
  }

  // --- 1. DYNAMIC NON-BLOCKING VOLTAGE SWEEP (Runs every 4ms) ---
  if (currentMillis - lastDacUpdate >= dacInterval) {
    lastDacUpdate = currentMillis;

    if (currentValue != targetValue) {
      int step = (currentValue < targetValue) ? stepOpen : stepClose;
      currentValue += step;

      // Prevent target overshoot
      if ((step > 0 && currentValue > targetValue) || (step < 0 && currentValue < targetValue)) {
        currentValue = targetValue;
      }

      currentValue = constrain(currentValue, 0, 4095);
      dac.setVoltage(currentValue, false);
    }
  }

  // --- 2. DIAGNOSTIC TELEMETRY PIPELINE (Runs every 500ms) ---
  if (currentMillis - lastLogTime >= logInterval) {
    lastLogTime = currentMillis;

    float voltage = (currentValue * DAC_VDD) / 4095.0f;  // Calculated output voltage

    String line = "OPEN_CMD: ";
    line += ecuDrivingOpen ? "ACTIVE | " : "OFF    | ";

    line += "CLOSE_CMD: ";
    line += ecuDrivingClose ? "ACTIVE | " : "OFF    | ";

    line += "Dir: " + lastActiveDirection;
    while (line.length() < 42) line += " ";  // Column alignment

    line += " | DAC: " + String(currentValue);
    line += " (~" + String(voltage, 3) + "V)";

    if (currentValue == targetValue) {
      line += " [Stable]";
    } else {
      line += " [Sweeping...]";
    }

    sendLine(line);
  }
}