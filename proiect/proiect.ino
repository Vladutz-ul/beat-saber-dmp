#include <SPI.h>
#include <SD.h>
#include <Wire.h>
#include <Adafruit_GFX.h>
#include <Adafruit_SSD1306.h>

//pin definitions
//microsd (hardware spi: d11 mosi, d12 miso, d13 sck)
constexpr uint8_t SD_CS_PIN = 10;

//max7219 8x32 matrix (4 daisy-chained 8x8 modules)
constexpr uint8_t MAX_DIN_PIN = 7;
constexpr uint8_t MAX_CLK_PIN = 6;
constexpr uint8_t MAX_CS_PIN  = 5;
constexpr uint8_t NUM_MATRICES = 4;

//orientation tweaks for fc-16 8x32 modules
constexpr bool SWAP_XY  = true;
constexpr bool MIRROR_X = false;
constexpr bool MIRROR_Y = false;

//rotary encoder
constexpr uint8_t ENC_CLK_PIN = 2;
constexpr uint8_t ENC_DT_PIN  = 3;
constexpr uint8_t ENC_SW_PIN  = 4;

//left & right ultrasonic sensors (slashes)
constexpr uint8_t US_LEFT_TRIG_PIN  = 8;
constexpr uint8_t US_LEFT_ECHO_PIN  = 9;
constexpr uint8_t US_RIGHT_TRIG_PIN = A0;
constexpr uint8_t US_RIGHT_ECHO_PIN = A1;

//photoresistor (parry sensor)
constexpr uint8_t LDR_PIN = A2;

//passive buzzer
constexpr uint8_t BUZZER_PIN = A3;

//display & game constants
constexpr uint8_t SCREEN_WIDTH  = 128;
constexpr uint8_t SCREEN_HEIGHT = 64;
Adafruit_SSD1306 display(SCREEN_WIDTH, SCREEN_HEIGHT, &Wire, -1);

constexpr uint8_t  MAX_TRACKS       = 10;
constexpr uint8_t  NOTE_POOL_SIZE   = 24;
constexpr uint16_t FALL_DURATION_MS = 1500; //travel duration across 16 columns
constexpr uint16_t HIT_WINDOW_MS    = 220;  //+- 170 ms timing tolerance
constexpr uint16_t PERFECT_WIN_MS   = 90;   //+- 70 ms for perfect
constexpr uint16_t TRIGGER_DIST_CM  = 18;   //hand wave distance threshold
constexpr float    LDR_PARRY_RATIO  = 0.65f;//trigger parry when light drops below 65% of baseline

//data structures
struct TrackInfo {
  char filename[16];
  char title[22];
  uint16_t bpm;
};

struct ActiveNote {
  bool active;
  uint32_t hitTimeMs;
  uint8_t side;      //0 = left zone (us left), 1 = right zone (us right)
  uint8_t row;       //vertical position 0..7
  uint8_t type;      //0 = slash (left/right us), 1 = parry (ldr cover)
  uint16_t freqHz;
};

enum GameState {
  STATE_SD_ERROR,
  STATE_MENU,
  STATE_PLAYING,
  STATE_RESULTS
};

//global state
GameState currentState = STATE_MENU;

TrackInfo tracks[MAX_TRACKS];
uint8_t trackCount = 0;
int8_t selectedTrack = 0;

uint8_t screenCols[32] = {0};

File activeTrackFile;
ActiveNote notePool[NOTE_POOL_SIZE];
ActiveNote nextBufferedNote;
bool hasBufferedNote = false;
bool endOfTrackFile  = false;

uint32_t songStartTimeMs = 0;
uint32_t lastUltrasonicPollMs = 0;
uint8_t  usPollToggle = 0;

uint16_t ldrBaseline = 600;
bool leftSlashTriggered  = false;
bool rightSlashTriggered = false;
bool parryTriggered      = false;
bool prevLeftState       = false;
bool prevRightState      = false;
bool prevParryState      = false;

uint32_t score = 0;
uint16_t combo = 0;
uint16_t maxCombo = 0;
uint16_t perfectHits = 0;
uint16_t goodHits = 0;
uint16_t missedNotes = 0;
const char* lastJudgement = "READY";
uint32_t judgementClearMs = 0;

volatile int8_t encoderDelta = 0;
uint32_t lastButtonPressMs = 0;

//max7219 8x32 driver
void max7219SendAll(uint8_t reg, uint8_t data) {
  digitalWrite(MAX_CS_PIN, LOW);
  for (uint8_t m = 0; m < NUM_MATRICES; m++) {
    shiftOut(MAX_DIN_PIN, MAX_CLK_PIN, MSBFIRST, reg);
    shiftOut(MAX_DIN_PIN, MAX_CLK_PIN, MSBFIRST, data);
  }
  digitalWrite(MAX_CS_PIN, HIGH);
}

void initMax7219() {
  pinMode(MAX_DIN_PIN, OUTPUT);
  pinMode(MAX_CLK_PIN, OUTPUT);
  pinMode(MAX_CS_PIN, OUTPUT);
  digitalWrite(MAX_CS_PIN, HIGH);

  max7219SendAll(0x09, 0x00);
  max7219SendAll(0x0A, 0x05);
  max7219SendAll(0x0B, 0x07);
  max7219SendAll(0x0C, 0x01);
  max7219SendAll(0x0F, 0x00);

  for (uint8_t r = 1; r <= 8; r++) {
    max7219SendAll(r, 0x00);
  }
}

void clearFramebuffer() {
  for (uint8_t x = 0; x < 32; x++) {
    screenCols[x] = 0;
  }
}

void setPixel32x8(uint8_t x, uint8_t y, bool on) {
  if (x >= 32 || y >= 8) return;
  if (MIRROR_X) x = 31 - x;
  if (MIRROR_Y) y = 7 - y;

  if (on) {
    screenCols[x] |= (1 << y);
  } else {
    screenCols[x] &= ~(1 << y);
  }
}

void flushMatrix32x8() {
  uint8_t chipRegs[NUM_MATRICES][8] = {0};

  for (uint8_t x = 0; x < 32; x++) {
    uint8_t chipIdx = 3 - (x / 8);
    uint8_t localX  = x % 8;

    for (uint8_t y = 0; y < 8; y++) {
      if (screenCols[x] & (1 << y)) {
        if (SWAP_XY) {
          chipRegs[chipIdx][y] |= (1 << (7 - localX));
        } else {
          chipRegs[chipIdx][localX] |= (1 << y);
        }
      }
    }
  }

  for (uint8_t reg = 0; reg < 8; reg++) {
    digitalWrite(MAX_CS_PIN, LOW);
    for (int8_t m = NUM_MATRICES - 1; m >= 0; m--) {
      shiftOut(MAX_DIN_PIN, MAX_CLK_PIN, MSBFIRST, reg + 1);
      shiftOut(MAX_DIN_PIN, MAX_CLK_PIN, MSBFIRST, chipRegs[m][reg]);
    }
    digitalWrite(MAX_CS_PIN, HIGH);
  }
}

//encoder interrupt
void onEncoderISR() {
  static uint32_t lastIsrUs = 0;
  uint32_t nowUs = micros();
  if (nowUs - lastIsrUs < 2500) return;
  lastIsrUs = nowUs;

  if (digitalRead(ENC_DT_PIN) == HIGH) {
    encoderDelta++;
  } else {
    encoderDelta--;
  }
}

//sensors & input polling
uint16_t calibrateLDR() {
  uint32_t sum = 0;
  for (uint8_t i = 0; i < 16; i++) {
    sum += analogRead(LDR_PIN);
    delay(2);
  }
  return static_cast<uint16_t>(sum / 16);
}

uint16_t readDistanceCm(uint8_t trigPin, uint8_t echoPin) {
  digitalWrite(trigPin, LOW);
  delayMicroseconds(2);
  digitalWrite(trigPin, HIGH);
  delayMicroseconds(10);
  digitalWrite(trigPin, LOW);

  unsigned long duration = pulseIn(echoPin, HIGH, 4500);
  if (duration == 0) return 999;
  return static_cast<uint16_t>(duration * 0.0343f / 2.0f);
}

void pollInputs() {
  leftSlashTriggered  = false;
  rightSlashTriggered = false;
  parryTriggered      = false;

  uint16_t currentLight = analogRead(LDR_PIN);
  uint16_t parryThreshold = static_cast<uint16_t>(ldrBaseline * LDR_PARRY_RATIO);
  bool currentParry = (currentLight < parryThreshold);
  if (currentParry && !prevParryState) {
    parryTriggered = true;
  }
  prevParryState = currentParry;

  uint32_t now = millis();
  if (now - lastUltrasonicPollMs >= 15) {
    lastUltrasonicPollMs = now;
    if (usPollToggle == 0) {
      uint16_t dLeft = readDistanceCm(US_LEFT_TRIG_PIN, US_LEFT_ECHO_PIN);
      bool currentLeft = (dLeft <= TRIGGER_DIST_CM);
      leftSlashTriggered = (currentLeft && !prevLeftState);
      prevLeftState = currentLeft;
      usPollToggle = 1;
    } else {
      uint16_t dRight = readDistanceCm(US_RIGHT_TRIG_PIN, US_RIGHT_ECHO_PIN);
      bool currentRight = (dRight <= TRIGGER_DIST_CM);
      rightSlashTriggered = (currentRight && !prevRightState);
      prevRightState = currentRight;
      usPollToggle = 0;
    }
  }
}

//sd card loading
bool loadTrackIndex() {
  File indexFile = SD.open("tracks.txt");
  if (!indexFile) return false;

  trackCount = 0;
  while (indexFile.available() && trackCount < MAX_TRACKS) {
    String line = indexFile.readStringUntil('\n');
    line.trim();
    if (line.length() == 0 || line.startsWith("#")) continue;

    int firstSep  = line.indexOf('|');
    int secondSep = line.indexOf('|', firstSep + 1);
    if (firstSep == -1 || secondSep == -1) continue;

    String fname = line.substring(0, firstSep);
    String title = line.substring(firstSep + 1, secondSep);
    uint16_t bpm = line.substring(secondSep + 1).toInt();

    fname.toCharArray(tracks[trackCount].filename, sizeof(tracks[trackCount].filename));
    title.toCharArray(tracks[trackCount].title, sizeof(tracks[trackCount].title));
    tracks[trackCount].bpm = bpm;
    trackCount++;
  }
  indexFile.close();
  return (trackCount > 0);
}

bool readNextNoteFromFile(ActiveNote &outNote) {
  while (activeTrackFile && activeTrackFile.available()) {
    String line = activeTrackFile.readStringUntil('\n');
    line.trim();
    if (line.length() == 0 || line.startsWith("#")) continue;

    int c1 = line.indexOf(',');
    int c2 = line.indexOf(',', c1 + 1);
    int c3 = line.indexOf(',', c2 + 1);
    int c4 = line.indexOf(',', c3 + 1);
    if (c1 == -1 || c2 == -1 || c3 == -1 || c4 == -1) continue;

    outNote.active    = true;
    outNote.hitTimeMs = strtoul(line.substring(0, c1).c_str(), nullptr, 10);
    outNote.side      = constrain(line.substring(c1 + 1, c2).toInt(), 0, 1);
    outNote.row       = constrain(line.substring(c2 + 1, c3).toInt(), 0, 7);
    outNote.type      = constrain(line.substring(c3 + 1, c4).toInt(), 0, 1);
    outNote.freqHz    = line.substring(c4 + 1).toInt();
    return true;
  }
  return false;
}

//track start & gameplay
void startTrack(uint8_t index) {
  for (uint8_t i = 0; i < NOTE_POOL_SIZE; i++) {
    notePool[i].active = false;
  }

  if (activeTrackFile) activeTrackFile.close();
  activeTrackFile = SD.open(tracks[index].filename);
  if (!activeTrackFile) {
    currentState = STATE_SD_ERROR;
    return;
  }

  ldrBaseline = calibrateLDR();
  prevLeftState = false;
  prevRightState = false;
  prevParryState = false;

  score = 0;
  combo = 0;
  maxCombo = 0;
  perfectHits = 0;
  goodHits = 0;
  missedNotes = 0;
  lastJudgement = "GO!";
  judgementClearMs = millis() + 800;

  endOfTrackFile = !readNextNoteFromFile(nextBufferedNote);
  hasBufferedNote = !endOfTrackFile;

  songStartTimeMs = millis();
  currentState = STATE_PLAYING;
}

void updateGameplay() {
  uint32_t elapsedMs = millis() - songStartTimeMs;

  //stream notes from sd card into active pool right before they enter the matrix
  while (hasBufferedNote && (nextBufferedNote.hitTimeMs <= elapsedMs + FALL_DURATION_MS + 200)) {
    bool placed = false;
    for (uint8_t i = 0; i < NOTE_POOL_SIZE; i++) {
      if (!notePool[i].active) {
        notePool[i] = nextBufferedNote;
        placed = true;
        break;
      }
    }
    if (!placed) break;

    if (readNextNoteFromFile(nextBufferedNote)) {
      hasBufferedNote = true;
    } else {
      hasBufferedNote = false;
      endOfTrackFile = true;
    }
  }

  pollInputs();

  if (leftSlashTriggered || rightSlashTriggered || parryTriggered) {
    int8_t bestIdx = -1;
    int32_t bestAbsDiff = HIT_WINDOW_MS + 1;

    for (uint8_t i = 0; i < NOTE_POOL_SIZE; i++) {
      if (!notePool[i].active) continue;

      bool inputMatchesNote = false;
      if (notePool[i].type == 1) {
        inputMatchesNote = parryTriggered;
      } else {
        if (notePool[i].side == 0 && leftSlashTriggered)  inputMatchesNote = true;
        if (notePool[i].side == 1 && rightSlashTriggered) inputMatchesNote = true;
      }

      if (!inputMatchesNote) continue;

      int32_t diff = static_cast<int32_t>(elapsedMs) - static_cast<int32_t>(notePool[i].hitTimeMs);
      int32_t absDiff = abs(diff);
      if (absDiff <= HIT_WINDOW_MS && absDiff < bestAbsDiff) {
        bestAbsDiff = absDiff;
        bestIdx = i;
      }
    }

    if (bestIdx != -1) {
      notePool[bestIdx].active = false;
      combo++;
      if (combo > maxCombo) maxCombo = combo;

      if (bestAbsDiff <= PERFECT_WIN_MS) {
        perfectHits++;
        score += 100 + (combo * 5);
        lastJudgement = (notePool[bestIdx].type == 1) ? "PARRY!!" : "PERFECT";
      } else {
        goodHits++;
        score += 50 + (combo * 2);
        lastJudgement = (notePool[bestIdx].type == 1) ? "PARRY" : "GOOD";
      }
      judgementClearMs = millis() + 450;
      tone(BUZZER_PIN, notePool[bestIdx].freqHz, 65);
    }
  }

  clearFramebuffer();

  bool beatPulse = ((elapsedMs / 250) % 2 == 0);
  for (uint8_t y = 0; y < 8; y++) {
    if (beatPulse || y == 0 || y == 7) {
      setPixel32x8(15, y, true);
      setPixel32x8(16, y, true);
    }
  }

  bool anyActiveLeft = false;
  for (uint8_t i = 0; i < NOTE_POOL_SIZE; i++) {
    if (!notePool[i].active) continue;

    int32_t timeUntilHit = static_cast<int32_t>(notePool[i].hitTimeMs) - static_cast<int32_t>(elapsedMs);

    if (timeUntilHit < -static_cast<int32_t>(HIT_WINDOW_MS)) {
      notePool[i].active = false;
      combo = 0;
      missedNotes++;
      lastJudgement = "MISS";
      judgementClearMs = millis() + 450;
      tone(BUZZER_PIN, 130, 80);
      continue;
    }

    anyActiveLeft = true;

    if (timeUntilHit <= static_cast<int32_t>(FALL_DURATION_MS)) {
      float progress = 1.0f - (static_cast<float>(timeUntilHit) / static_cast<float>(FALL_DURATION_MS));
      uint8_t stepsInward = constrain(static_cast<int8_t>(progress * 15.0f + 0.5f), 0, 15);
      uint8_t x = (notePool[i].side == 0) ? stepsInward : (31 - stepsInward);

      if (notePool[i].type == 1) {
        for (uint8_t y = 1; y <= 6; y++) {
          setPixel32x8(x, y, true);
        }
      } else {
        uint8_t r = constrain(notePool[i].row, 0, 6);
        setPixel32x8(x, r, true);
        setPixel32x8(x, r + 1, true);
        if (notePool[i].side == 0 && x > 0) {
          setPixel32x8(x - 1, r, true);
          setPixel32x8(x - 1, r + 1, true);
        } else if (notePool[i].side == 1 && x < 31) {
          setPixel32x8(x + 1, r, true);
          setPixel32x8(x + 1, r + 1, true);
        }
      }
    }
  }

  flushMatrix32x8();

  if (endOfTrackFile && !hasBufferedNote && !anyActiveLeft) {
    if (activeTrackFile) activeTrackFile.close();
    clearFramebuffer();
    flushMatrix32x8();
    currentState = STATE_RESULTS;
  }
}

//oled ui rendering
void drawMenuOLED() {
  display.clearDisplay();
  display.setTextSize(1);
  display.setTextColor(SSD1306_WHITE);

  display.setCursor(0, 0);
  display.println(F("== RHYTHM PARRY SD =="));
  display.drawLine(0, 10, 127, 10, SSD1306_WHITE);

  uint8_t startIdx = (selectedTrack > 2) ? (selectedTrack - 2) : 0;
  for (uint8_t i = 0; i < 4 && (startIdx + i) < trackCount; i++) {
    uint8_t idx = startIdx + i;
    display.setCursor(2, 15 + i * 11);
    if (idx == selectedTrack) {
      display.print(F("> "));
    } else {
      display.print(F("  "));
    }
    display.print(tracks[idx].title);
  }

  display.setCursor(0, 56);
  display.print(F("BPM: "));
  display.print(tracks[selectedTrack].bpm);
  display.print(F("  [PRESS]"));
  display.display();
}

void drawPlayingOLED() {
  static uint32_t lastOledUpdateMs = 0;
  if (millis() - lastOledUpdateMs < 80) return;
  lastOledUpdateMs = millis();

  display.clearDisplay();
  display.setTextColor(SSD1306_WHITE);

  display.setTextSize(1);
  display.setCursor(0, 0);
  display.print(tracks[selectedTrack].title);

  display.setCursor(0, 14);
  display.print(F("SCORE: "));
  display.print(score);

  display.setCursor(0, 26);
  display.print(F("COMBO: "));
  display.print(combo);
  display.print(F("x"));

  if (millis() < judgementClearMs) {
    display.setTextSize(2);
    display.setCursor(10, 44);
    display.print(lastJudgement);
  }
  display.display();
}

void drawResultsOLED() {
  display.clearDisplay();
  display.setTextColor(SSD1306_WHITE);

  display.setTextSize(1);
  display.setCursor(0, 0);
  display.println(F("== STAGE COMPLETE =="));

  display.setCursor(0, 13);
  display.print(F("Score:   "));
  display.println(score);

  display.setCursor(0, 23);
  display.print(F("MaxCmb:  "));
  display.println(maxCombo);

  display.setCursor(0, 33);
  display.print(F("Perf/Gd: "));
  display.print(perfectHits);
  display.print(F("/"));
  display.println(goodHits);

  display.setCursor(0, 43);
  display.print(F("Missed:  "));
  display.println(missedNotes);

  display.setCursor(0, 56);
  display.print(F("[PRESS FOR MENU]"));
  display.display();
}

void drawSDErrorOLED() {
  display.clearDisplay();
  display.setTextSize(1);
  display.setTextColor(SSD1306_WHITE);
  display.setCursor(0, 10);
  display.println(F("SD CARD ERROR!"));
  display.println(F("Check FAT32 format,"));
  display.println(F("CS=D10 & tracks.txt"));
  display.display();
}

//setup & main loop
void setup() {
  Serial.begin(115200);

  pinMode(ENC_CLK_PIN, INPUT_PULLUP);
  pinMode(ENC_DT_PIN, INPUT_PULLUP);
  pinMode(ENC_SW_PIN, INPUT_PULLUP);
  attachInterrupt(digitalPinToInterrupt(ENC_CLK_PIN), onEncoderISR, FALLING);

  pinMode(US_LEFT_TRIG_PIN, OUTPUT);
  pinMode(US_LEFT_ECHO_PIN, INPUT);
  pinMode(US_RIGHT_TRIG_PIN, OUTPUT);
  pinMode(US_RIGHT_ECHO_PIN, INPUT);
  pinMode(BUZZER_PIN, OUTPUT);

  initMax7219();

  if (!display.begin(SSD1306_SWITCHCAPVCC, 0x3C)) {
    while (true);
  }

  if (!SD.begin(SD_CS_PIN) || !loadTrackIndex()) {
    currentState = STATE_SD_ERROR;
    drawSDErrorOLED();
  } else {
    currentState = STATE_MENU;
    drawMenuOLED();
  }
}

void loop() {
  bool buttonClicked = false;
  if (digitalRead(ENC_SW_PIN) == LOW && (millis() - lastButtonPressMs > 250)) {
    lastButtonPressMs = millis();
    buttonClicked = true;
    tone(BUZZER_PIN, 880, 30);
  }

  switch (currentState) {
    case STATE_SD_ERROR:
      if (buttonClicked && SD.begin(SD_CS_PIN) && loadTrackIndex()) {
        currentState = STATE_MENU;
        drawMenuOLED();
      }
      break;

    case STATE_MENU: {
      noInterrupts();
      int8_t delta = encoderDelta;
      encoderDelta = 0;
      interrupts();

      if (delta != 0) {
        selectedTrack = (selectedTrack + delta) % trackCount;
        if (selectedTrack < 0) selectedTrack += trackCount;
        tone(BUZZER_PIN, 520, 15);
        drawMenuOLED();
      }

      if (buttonClicked) {
        startTrack(selectedTrack);
      }
      break;
    }

    case STATE_PLAYING:
      updateGameplay();
      if (currentState == STATE_PLAYING) {
        drawPlayingOLED();
      } else if (currentState == STATE_RESULTS) {
        drawResultsOLED();
      }
      break;

    case STATE_RESULTS:
      if (buttonClicked) {
        currentState = STATE_MENU;
        drawMenuOLED();
      }
      break;
  }
}