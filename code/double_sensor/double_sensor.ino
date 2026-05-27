//
// SaComm - Dual Sensor Version
//
// ESP32-C3 + 2x LD2410C
//

#define UART_BAUD 256000
#define RXD1 4
#define TXD1 3
#define RXD2 10
#define TXD2 9
#define LED_PIN 8   // ESP32-C3 onboard LED (LOW = ON)
#define BUZZER_PIN 2

// UART frame constants
const uint8_t HEADER[4] = {0xF4, 0xF3, 0xF2, 0xF1};
const uint8_t TAIL[4]   = {0xF8, 0xF7, 0xF6, 0xF5};

enum ParseState {
  WAIT_HEADER,
  READ_LENGTH,
  READ_PAYLOAD,
  READ_TAIL
};

// -----------------------------
// UART frame variables
// -----------------------------
struct FrameState {
  ParseState state = WAIT_HEADER;

  uint8_t headerIndex = 0;
  uint8_t tailIndex   = 0;

  uint16_t payloadLength = 0;
  uint8_t payload[64];
  uint16_t payloadIndex = 0;

  uint8_t lengthBytes[2];
  uint8_t lengthIndex = 0;
};

FrameState frameState_1; // UART frame variables for sensor 1
FrameState frameState_2; // UART frame variables for sensor 2

// ===============================
// SYSTEM STATE MACHINE
// ===============================
enum SystemState {
  IDLE,
  APPROACHING
};

SystemState currentState = IDLE;

int lastDistance = -1;

int startConfirmCount = 0;
int stopConfirmCount  = 0;

int previousDistance = -1;
int trendStartCount  = 0;
int trendStopCount   = 0;

const int REQUIRED_TREND_START = 3;
const int REQUIRED_TREND_STOP  = 5;
const int START_THRESHOLD = 2;
const int STOP_THRESHOLD  = 4;

const int REQUIRED_START_COUNT = 2;
const int REQUIRED_STOP_COUNT  = 3;
const int HUMAN_ENERGY_THRESHOLD = 30;

// filtering stuff
float filteredDistance = 0;
bool filterInitialized = false;

const float FILTER_ALPHA = 0.2; 


// -----------------------------
// SETUP
// -----------------------------
HardwareSerial radar1(0);  // UART0 (default)
HardwareSerial radar2(1);  // UART1

void setup() {
  Serial.begin(115200);
  // Setup for LD2410C sensors
  radar1.begin(UART_BAUD, SERIAL_8N1, RXD1, TXD1);
  radar2.begin(UART_BAUD, SERIAL_8N1, RXD2, TXD2);

  // Setup for the onboard LED
  pinMode(LED_PIN, OUTPUT);
  digitalWrite(LED_PIN, HIGH); // LED OFF

  // Setup LEDC for buzzer - ESP32 3.x API
  ledcAttach(BUZZER_PIN, 1000, 8);  // 2kHz tone, 8-bit resolution

  delay(200);

  Serial.println("SaComm Started!");
}

// -----------------------------
// MAIN LOOP
// -----------------------------
void loop() {
  // Sensor 1 UART parsing
  while (radar1.available()) {
    uint8_t b = radar1.read();

    switch (frameState_1.state) {
      case WAIT_HEADER:
        if (b == HEADER[frameState_1.headerIndex]) {
          frameState_1.headerIndex++;
          if (frameState_1.headerIndex == 4) {
            frameState_1.headerIndex = 0;
            frameState_1.state = READ_LENGTH;
          }
        } else {
          frameState_1.headerIndex = 0;
        }
        break;

      case READ_LENGTH:
        frameState_1.lengthBytes[frameState_1.lengthIndex++] = b;
        if (frameState_1.lengthIndex == 2) {
          frameState_1.payloadLength = frameState_1.lengthBytes[0] | (frameState_1.lengthBytes[1] << 8);
          frameState_1.lengthIndex = 0;
          frameState_1.payloadIndex = 0;

          if (frameState_1.payloadLength > sizeof(frameState_1.payload)) {
            frameState_1.state = WAIT_HEADER;  // invalid frame protection
          } else {
            frameState_1.state = READ_PAYLOAD;
          }
        }
        break;

        case READ_PAYLOAD:
          frameState_1.payload[frameState_1.payloadIndex++] = b;
          if (frameState_1.payloadIndex >= frameState_1.payloadLength) {
            frameState_1.tailIndex = 0;
            frameState_1.state = READ_TAIL;
          }
          break;

      case READ_TAIL:
        if (b == TAIL[frameState_1.tailIndex]) {
          frameState_1.tailIndex++;
          if (frameState_1.tailIndex == 4) {
            frameState_1.tailIndex = 0;
            parsePayload(frameState_1.payload, frameState_1.payloadLength);
            frameState_1.state = WAIT_HEADER;
          }
        } else {
          frameState_1.state = WAIT_HEADER;  // resync on failure
        }
        break;
    }
  }

  // Sensor 2 UART parsing
  while (radar2.available()) {
    uint8_t b = radar2.read();

    switch (frameState_2.state) {
      case WAIT_HEADER:
        if (b == HEADER[frameState_2.headerIndex]) {
          frameState_2.headerIndex++;
          if (frameState_2.headerIndex == 4) {
            frameState_2.headerIndex = 0;
            frameState_2.state = READ_LENGTH;
          }
        } else {
          frameState_2.headerIndex = 0;
        }
        break;

      case READ_LENGTH:
        frameState_2.lengthBytes[frameState_2.lengthIndex++] = b;
        if (frameState_2.lengthIndex == 2) {
          frameState_2.payloadLength = frameState_2.lengthBytes[0] | (frameState_2.lengthBytes[1] << 8);
          frameState_2.lengthIndex = 0;
          frameState_2.payloadIndex = 0;

          if (frameState_2.payloadLength > sizeof(frameState_2.payload)) {
            frameState_2.state = WAIT_HEADER;  // invalid frame protection
          } else {
            frameState_2.state = READ_PAYLOAD;
          }
        }
        break;

        case READ_PAYLOAD:
          frameState_2.payload[frameState_2.payloadIndex++] = b;
          if (frameState_2.payloadIndex >= frameState_2.payloadLength) {
            frameState_2.tailIndex = 0;
            frameState_2.state = READ_TAIL;
          }
          break;

      case READ_TAIL:
        if (b == TAIL[frameState_2.tailIndex]) {
          frameState_2.tailIndex++;
          if (frameState_2.tailIndex == 4) {
            frameState_2.tailIndex = 0;
            parsePayload(frameState_2.payload, frameState_2.payloadLength);
            frameState_2.state = WAIT_HEADER;
          }
        } else {
          frameState_2.state = WAIT_HEADER;  // resync on failure
        }
        break;
    }
  }
}

// -----------------------------
// Parsing payload
// -----------------------------
void parsePayload(uint8_t* data, uint16_t len) {
  if (len < 11) return;
  if (data[0] != 0x02 || data[1] != 0xAA) return;

  uint8_t targetState = data[2];
  uint16_t movingDistance = data[3] | (data[4] << 8);

  // -----------------------------
  // LOW PASS FILTER
  // -----------------------------
  if (!filterInitialized) {
    filteredDistance = movingDistance;
    filterInitialized = true;
  } else {
    filteredDistance =
        FILTER_ALPHA * movingDistance +
        (1.0 - FILTER_ALPHA) * filteredDistance;
  }

  uint8_t  movingEnergy        = data[5];

  uint16_t stationaryDistance  = data[6] | (data[7] << 8);
  uint8_t  stationaryEnergy    = data[8];

  // -----------------------------
  // ENERGY FILTERING
  // -----------------------------
  bool validMoving     = (movingEnergy >= HUMAN_ENERGY_THRESHOLD);
  bool validStationary = (stationaryEnergy >= HUMAN_ENERGY_THRESHOLD);

  // =============================
  // STATE LOGIC
  // =============================
  switch (currentState) {
    // ---------------------------------
    // IDLE STATE
    // ---------------------------------
    case IDLE:
      if ((targetState == 1 || targetState == 3) && validMoving) {
        if (previousDistance != -1) {
          int delta = previousDistance - (int)filteredDistance;

          if (delta > START_THRESHOLD) {
            trendStartCount++;
          } else {
            trendStartCount = 0;
          }

          if (trendStartCount >= 2) {   // only 2 frames needed

            currentState = APPROACHING;
            lastDistance = previousDistance;   // <-- key change

            digitalWrite(LED_PIN, LOW);
            digitalWrite(BUZZER_PIN, LOW);
            ledcWrite(BUZZER_PIN, 128);  // Buzzer on (50% duty cycle)

            Serial.print("Approach started at: ");
            Serial.print(lastDistance);
            Serial.println(" cm");

            trendStartCount = 0;
          }
        }

        previousDistance = (int)filteredDistance;
      } else {
        trendStartCount = 0;
        previousDistance = -1;
      }
      break;
    // ---------------------------------
    // APPROACHING STATE
    // ---------------------------------
    case APPROACHING:
      if ((targetState == 1 || targetState == 3) && validMoving) {
        if (previousDistance != -1) {
          int delta = previousDistance - (int)filteredDistance;
          // Still approaching
          if (delta > STOP_THRESHOLD) {
            trendStopCount = 0;
          }
          // Distance stable or increasing
          else if (abs(delta) <= STOP_THRESHOLD || delta < 0) {
            trendStopCount++;
          }

          if (trendStopCount >= REQUIRED_TREND_STOP) {
            Serial.print("Approach stopped at: ");
            Serial.print(previousDistance);
            Serial.println(" cm");

            digitalWrite(LED_PIN, HIGH);
            digitalWrite(BUZZER_PIN, HIGH);
            ledcWrite(BUZZER_PIN, 0);  // Buzzer off

            currentState = IDLE;
            lastDistance = -1;
            previousDistance = -1;
            trendStopCount = 0;
          }
        }
        previousDistance = (int)filteredDistance;
      } else {
        trendStopCount++;
      }
      break;
  }
}

