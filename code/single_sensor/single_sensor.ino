//
// SaComm - Single Sensor Version
//
// ESP32-C3 + LD2410C
//

#define UART_BAUD 256000
#define RXD1 4 
#define TXD1 3
#define LED_PIN 8   // ESP32-C3 onboard LED (LOW = ON)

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

FrameState frameState;

// -----------------------------
// SYSTEM STATE MACHINE
// -----------------------------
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

const float FILTER_ALPHA = 0.5; 


// -----------------------------
// SETUP
// -----------------------------
void setup() {
  Serial.begin(115200);
  Serial1.begin(UART_BAUD, SERIAL_8N1, RXD1, TXD1);

  pinMode(LED_PIN, OUTPUT);
  digitalWrite(LED_PIN, HIGH); // LED OFF

  delay(200);

  Serial.println("SaComm Started!");
}

// -----------------------------
// MAIN LOOP
// -----------------------------
void loop() {
  while (Serial1.available()) {
    uint8_t b = Serial1.read();

    switch (frameState.state) {
      case WAIT_HEADER:
        if (b == HEADER[frameState.headerIndex]) {
          frameState.headerIndex++;
          if (frameState.headerIndex == 4) {
            frameState.headerIndex = 0;
            frameState.state = READ_LENGTH;
          }
        } else {
          frameState.headerIndex = 0;
        }
        break;

      case READ_LENGTH:
        frameState.lengthBytes[frameState.lengthIndex++] = b;
        if (frameState.lengthIndex == 2) {
          frameState.payloadLength = frameState.lengthBytes[0] | (frameState.lengthBytes[1] << 8);
          frameState.lengthIndex = 0;
          frameState.payloadIndex = 0;

          if (frameState.payloadLength > sizeof(frameState.payload)) {
            frameState.state = WAIT_HEADER;  // invalid frame protection
          } else {
            frameState.state = READ_PAYLOAD;
          }
        }
        break;

        case READ_PAYLOAD:
          frameState.payload[frameState.payloadIndex++] = b;
          if (frameState.payloadIndex >= frameState.payloadLength) {
            frameState.tailIndex = 0;
            frameState.state = READ_TAIL;
          }
          break;

      case READ_TAIL:
        if (b == TAIL[frameState.tailIndex]) {
          frameState.tailIndex++;
          if (frameState.tailIndex == 4) {
            frameState.tailIndex = 0;
            parsePayload(frameState.payload, frameState.payloadLength);
            frameState.state = WAIT_HEADER;
          }
        } else {
          frameState.state = WAIT_HEADER;  // resync on failure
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