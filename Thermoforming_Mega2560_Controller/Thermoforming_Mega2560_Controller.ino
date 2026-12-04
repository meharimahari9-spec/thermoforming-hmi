// THERMOFORMING MACHINE CONTROLLER - Arduino Mega 2560   (v12.3, pairs with HMI v12.3)
// v12: cycle order follows the machine: FEED (roller) -> CLAMP CLOSE -> HEATER IN
//      -> wait TEMP_READY + soak -> HEATER OUT -> MOLD UP -> PLUG DOWN -> VACUUM
//      -> PLUG UP -> COOLING -> MOLD DOWN -> RELEASE -> CLAMP OPEN.
//      HOME: plug UP, heater OUT, mold DOWN, clamp OPEN. Clamp-open coil on pin 51.
// v12.1: state dispatch uses if/else instead of switch (the switch jump table
//      failed on the real Mega with the ArduinoDroid compiler).
// v12.2: relay board is active LOW. Runs without the HMI: the last mode chosen on
//      the HMI is saved; after power-up with no HMI, the physical START button homes
//      the machine in that mode, and START again runs a cycle. A cycle in progress
//      finishes even if the USB cable is pulled (the Mega needs its own power supply).
// v12.3: a repeated MODE command (the HMI sends it on START and on reconnect)
//      no longer restarts homing. DRY RUN homing is 5 s per step (cycle steps 30 s).
// Serial HMI protocol: MODE,DRYRUN | MODE,PRODUCTION
// CFG,<forming sec>,<cooling sec>,<target pieces>,<pieces per cycle>
// START | STOP | ESTOP | STATUS | COUNTRESET | POTMODE | HMIMODE
// STATUS: S,<state>,<outputMask>,<tempReady>,<faultCode>
// Production: P,<cycles>,<target>,<pieces/cycle>,<total pieces>,<forming sec>,<cooling sec>
//
// IMPORTANT:
// Test first with actuator, heater and motor power disconnected.
// Hardware E-STOP must independently remove hazardous power.

#include <EEPROM.h>

// ---------------- Pins ----------------
const byte START_BTN = 22;
const byte STOP_BTN = 23;
const byte ESTOP_MONITOR = 24;

const byte CLAMP_CLOSED_LIMIT = 26;
const byte CLAMP_OPEN_LIMIT = 27;
const byte HEATER_IN_LIMIT = 28;
const byte HEATER_OUT_LIMIT = 29;
const byte MOLD_DOWN_LIMIT = 30;
const byte MOLD_UP_LIMIT = 31;
const byte TEMP_READY_SIGNAL = 32;
const byte RELEASE_LIMIT = 33;
const byte ROLLER_LIMIT = 34;
const byte PLUG_UP_LIMIT = 35;
const byte PLUG_DOWN_LIMIT = 36;
const byte TIME_POT = A1;

const byte CLAMP_SOL = 40;        // 5/2 double-solenoid valve: CLOSE coil
const byte CLAMP_OPEN_SOL = 51;   // 5/2 double-solenoid valve: OPEN coil
const byte HEATER_MOVE_IN = 41;
const byte HEATER_MOVE_OUT = 42;
const byte MOLD_DOWN_SOL = 43;
const byte MOLD_UP_SOL = 44;
const byte VACUUM_PUMP = 45;
const byte VACUUM_SOL = 46;
const byte RELEASE_SOL = 47;
const byte ALARM_BUZZER = 48;
const byte PLUG_SOL = 49;
const byte ROLLER_MOTOR = 50;

// false = relay board is active LOW (relay ON when the pin is LOW).
const bool RELAY_ACTIVE_HIGH = false;

const byte ESTOP_TRIPPED_LEVEL = HIGH;
const bool TEMP_READY_ACTIVE_HIGH = true;

const byte RELAY_ON = RELAY_ACTIVE_HIGH ? HIGH : LOW;
const byte RELAY_OFF = RELAY_ACTIVE_HIGH ? LOW : HIGH;

// ---------------- Timing ----------------
// DRY RUN: every step is timed (no limit switches, no TEMP_READY signal).
const unsigned long CLAMP_TRAVEL_MS = 30000;
const unsigned long HEATER_TRAVEL_MS = 30000;
const unsigned long MOLD_TRAVEL_MS = 30000;
const unsigned long PLUG_TRAVEL_MS = 30000;
const unsigned long ROLLER_TRAVEL_MS = 30000;
const unsigned long DRY_SOAK_TIME = 30000;
const unsigned long DRY_RELEASE_TIME = 30000;
const unsigned long DRY_HOME_STEP_MS = 5000;   // DRY RUN homing: 5 s per step

const unsigned long SOAK_TIME = 5000;
// PRODUCTION: a move that has not reached its limit switch within 30 s is a fault.
const unsigned long MOVE_TIMEOUT = 30000;   // clamp, heater, mold, plug
const unsigned long FEED_TIMEOUT = 60000;   // roller feed
const unsigned long HEAT_TIMEOUT = 300000;
const unsigned long RELEASE_TIME = 1000;
const unsigned long HEATER_SETTLE = 1000;
const unsigned long DEFAULT_COOL = 5000;
const unsigned long DONE_DWELL = 300;
const unsigned long DEBOUNCE_MS = 20;
const unsigned long STATUS_PERIOD = 200;

// ---------------- Production data ----------------
unsigned long formingTime = 10000;
unsigned long coolingTime = DEFAULT_COOL;

bool hmiTimes = true;
bool potMode = false;

uint16_t targetPieces = 0;
uint16_t piecesPerCycle = 6;

uint32_t completedCycles = 0;
uint32_t completedPieces = 0;

// ---------------- States ----------------
const byte ST_HOME = 0;
const byte ST_CLAMP_SHEET = 1;
const byte ST_HEATER_POSITION = 2;
const byte ST_HEATING = 3;
const byte ST_HEATER_RETRACT = 4;
const byte ST_MOLD_UP = 5;
const byte ST_MOLD_UP_CONFIRM = 6;
const byte ST_VACUUM_ON = 7;
const byte ST_FORMING = 8;
const byte ST_VACUUM_OFF = 9;
const byte ST_COOLING = 10;
const byte ST_MOLD_DOWN = 11;
const byte ST_RELEASE = 12;
const byte ST_PULLING = 13;
const byte ST_CYCLE_DONE = 14;
const byte ST_READY = 15;
const byte ST_FAULT = 16;
const byte ST_POWER_RECOVERY = 17;
const byte ST_PLUG_DOWN = 18;
const byte ST_PLUG_UP = 19;
const byte ST_FEED = 20;
const byte ST_CLAMP_OPEN = 21;

// ---------------- Fault codes ----------------
const byte F_NONE = 0;
const byte F_ESTOP = 1;
const byte F_CLAMP = 2;
const byte F_HEATER_IN = 3;
const byte F_HEAT_TIMEOUT = 4;
const byte F_HEATER_OUT = 5;
const byte F_MOLD_UP = 6;
const byte F_MOLD_UP_LOST = 7;
const byte F_MOLD_DOWN = 8;
const byte F_ROLLER = 9;
const byte F_POWER = 10;
const byte F_HMI_ESTOP = 11;
const byte F_PLUG_DOWN = 12;
const byte F_PLUG_UP = 13;
const byte F_PLUG_NOT_UP = 14;
const byte F_CLAMP_OPEN = 15;
const byte F_MOLD_NOT_DOWN = 16;

// ---------------- Machine mode ----------------
enum Mode : byte {
  MODE_PRODUCTION = 0,
  MODE_DRYRUN = 1
};

Mode machineMode = MODE_PRODUCTION;

byte state = ST_HOME;
byte faultCode = F_NONE;

unsigned long stateStart = 0;
unsigned long soakStart = 0;
unsigned long settleStart = 0;

bool soaking = false;
bool settling = false;
bool feedArmed = false;

// ---------------- Inputs ----------------
#define N_IN 14

enum {
  IN_START,
  IN_STOP,
  IN_ESTOP,
  IN_CLAMP_CLOSED,
  IN_CLAMP_OPEN,
  IN_HEATER_IN,
  IN_HEATER_OUT,
  IN_MOLD_DOWN,
  IN_MOLD_UP,
  IN_TEMP_READY,
  IN_RELEASE,
  IN_ROLLER,
  IN_PLUG_UP,
  IN_PLUG_DOWN
};

const byte IN_PIN[N_IN] = {
  START_BTN,
  STOP_BTN,
  ESTOP_MONITOR,
  CLAMP_CLOSED_LIMIT,
  CLAMP_OPEN_LIMIT,
  HEATER_IN_LIMIT,
  HEATER_OUT_LIMIT,
  MOLD_DOWN_LIMIT,
  MOLD_UP_LIMIT,
  TEMP_READY_SIGNAL,
  RELEASE_LIMIT,
  ROLLER_LIMIT,
  PLUG_UP_LIMIT,
  PLUG_DOWN_LIMIT
};

const byte IN_ACTIVE[N_IN] = {
  LOW,
  LOW,
  ESTOP_TRIPPED_LEVEL,
  LOW,
  LOW,
  LOW,
  LOW,
  LOW,
  LOW,
  (TEMP_READY_ACTIVE_HIGH ? HIGH : LOW),
  LOW,
  LOW,
  LOW,
  LOW
};

bool inRaw[N_IN];
bool inAct[N_IN];
unsigned long inTime[N_IN];

bool active(byte i) {
  return inAct[i];
}

void updateInputs(unsigned long now) {
  for (byte i = 0; i < N_IN; i++) {
    bool raw = digitalRead(IN_PIN[i]) == IN_ACTIVE[i];

    if (raw != inRaw[i]) {
      inRaw[i] = raw;
      inTime[i] = now;
    } else if (raw != inAct[i] &&
               now - inTime[i] >= DEBOUNCE_MS) {
      inAct[i] = raw;
    }
  }
}

// ---------------- Outputs ----------------
#define N_OUT 12

const byte OUT_PIN[N_OUT] = {
  CLAMP_SOL,
  HEATER_MOVE_IN,
  HEATER_MOVE_OUT,
  MOLD_DOWN_SOL,
  MOLD_UP_SOL,
  VACUUM_PUMP,
  VACUUM_SOL,
  RELEASE_SOL,
  ALARM_BUZZER,
  PLUG_SOL,
  ROLLER_MOTOR,
  CLAMP_OPEN_SOL
};

void relay(byte pin, bool on) {
  digitalWrite(pin, on ? RELAY_ON : RELAY_OFF);
}

void plug(bool down) {
  relay(PLUG_SOL, down);
}

void allOutputsOff() {
  for (byte i = 0; i < N_OUT; i++) {
    if (i != 8) {
      relay(OUT_PIN[i], false);
    }
  }
}

// ---------------- EEPROM saved mode ----------------
const int MODE_ADDR = 8;   // 0 = PRODUCTION, 1 = DRY RUN, other = never chosen

void saveMode() {
  EEPROM.update(MODE_ADDR, (byte)machineMode);
}

// ---------------- EEPROM power journal ----------------
const int J_BASE = 16;
const int J_SLOTS = 256;

const byte J_IDLE = 0x00;
const byte J_RUN = 0x01;
const byte J_NONE = 0xFF;

int jHead = 0;
bool jRun = false;

byte journalLoad() {
  for (int i = 0; i < J_SLOTS; i++) {
    byte cur = EEPROM.read(J_BASE + i);
    byte nxt = EEPROM.read(J_BASE + ((i + 1) % J_SLOTS));

    if (cur != J_NONE && nxt == J_NONE) {
      jHead = (i + 1) % J_SLOTS;
      return cur;
    }
  }

  jHead = 0;
  return J_NONE;
}

void runFlag(bool r) {
  if (r == jRun) return;

  jRun = r;

  EEPROM.update(J_BASE + jHead, r ? J_RUN : J_IDLE);

  int nx = (jHead + 1) % J_SLOTS;
  EEPROM.update(J_BASE + nx, J_NONE);

  jHead = nx;
}

// ---------------- EEPROM production record ----------------
struct __attribute__((packed)) PersistRecord {
  uint16_t magic;
  uint32_t sequence;
  uint16_t formingSec;
  uint16_t coolingSec;
  uint16_t target;
  uint16_t pcs;
  uint32_t cycles;
  uint32_t totalPieces;
  uint8_t crc;
};

const uint16_t P_MAGIC = 0x5448;
const int P_BASE = 300;

uint32_t pSequence = 0;

int pSlots() {
  return (EEPROM.length() - P_BASE) / sizeof(PersistRecord);
}

uint8_t recordCrcBytes(const uint8_t *b) {
  uint8_t c = 0xA7;

  for (size_t i = 0; i < sizeof(PersistRecord) - 1; i++) {
    c ^= b[i];

    for (byte k = 0; k < 8; k++) {
      c = (c & 0x80) ? (c << 1) ^ 0x1D : c << 1;
    }
  }

  return c;
}

bool recordValidBytes(const uint8_t *data) {
  const PersistRecord &r = *(const PersistRecord *)data;

  return r.magic == P_MAGIC &&
         r.crc == recordCrcBytes(data) &&
         r.formingSec >= 1 &&
         r.formingSec <= 999 &&
         r.coolingSec >= 1 &&
         r.coolingSec <= 999 &&
         r.pcs >= 1 &&
         r.pcs <= 999;
}

void persistData() {
  PersistRecord r;

  r.magic = P_MAGIC;
  r.sequence = ++pSequence;
  r.formingSec = formingTime / 1000UL;
  r.coolingSec = coolingTime / 1000UL;
  r.target = targetPieces;
  r.pcs = piecesPerCycle;
  r.cycles = completedCycles;
  r.totalPieces = completedPieces;

  r.crc = recordCrcBytes((const uint8_t *)&r);

  int slots = pSlots();
  if (slots <= 0) return;

  int address =
    P_BASE + (pSequence % (uint32_t)slots) * sizeof(PersistRecord);

  EEPROM.put(address, r);
}

void loadData() {
  bool found = false;
  PersistRecord best;

  int slots = pSlots();

  for (int i = 0; i < slots; i++) {
    PersistRecord r;

    EEPROM.get(P_BASE + i * sizeof(PersistRecord), r);

    if (recordValidBytes((const uint8_t *)&r) &&
        (!found || (int32_t)(r.sequence - best.sequence) > 0)) {
      best = r;
      found = true;
    }
  }

  if (found) {
    pSequence = best.sequence;

    formingTime = (unsigned long)best.formingSec * 1000UL;
    coolingTime = (unsigned long)best.coolingSec * 1000UL;

    targetPieces = best.target;
    piecesPerCycle = best.pcs;

    completedCycles = best.cycles;
    completedPieces = best.totalPieces;

    hmiTimes = true;
  }
}

// ---------------- Serial status ----------------
void sendProduction() {
  Serial.print("P,");
  Serial.print(completedCycles);
  Serial.print(',');
  Serial.print(targetPieces);
  Serial.print(',');
  Serial.print(piecesPerCycle);
  Serial.print(',');
  Serial.print(completedPieces);
  Serial.print(',');
  Serial.print(formingTime / 1000UL);
  Serial.print(',');
  Serial.println(coolingTime / 1000UL);
}

bool hmiStart = false;
bool hmiStop = false;
bool hmiEstop = false;
bool statusNow = false;

bool modeLocked = false;
bool modeChosen = false;

void enterState(byte s);

// ---------------- HMI command handler ----------------
void handleHmi(char *cmd) {
  if (!strcmp(cmd, "START")) {
    hmiStart = true;
  }
  else if (!strcmp(cmd, "STOP")) {
    hmiStop = true;
  }
  else if (!strcmp(cmd, "ESTOP")) {
    hmiEstop = true;
  }
  else if (!strcmp(cmd, "STATUS")) {
    statusNow = true;
  }
  else if (!strncmp(cmd, "TEMP,", 5)) {
    Serial.println("E,TEMP,EXTERNAL");
  }
  else if (!strcmp(cmd, "SHUTDOWN_CONFIRM")) {
    Serial.println("E,SHUTDOWN,OK");
  }
  else if (!strncmp(cmd, "MODE,", 5)) {
    bool ok = state == ST_HOME || state == ST_READY ||
              state == ST_FAULT || state == ST_POWER_RECOVERY;

    if (!ok) {
      Serial.println("E,ERR,MODE_LOCKED");
      return;
    }

    if (!strcmp(cmd + 5, "DRYRUN")) {
      bool changed = !modeChosen || machineMode != MODE_DRYRUN;
      machineMode = MODE_DRYRUN;
      modeChosen = true;
      saveMode();
      if (state == ST_HOME && changed) enterState(ST_HOME);
      Serial.println("E,MODE,DRYRUN");
    }
    else if (!strcmp(cmd + 5, "PRODUCTION")) {
      bool changed = !modeChosen || machineMode != MODE_PRODUCTION;
      machineMode = MODE_PRODUCTION;
      modeChosen = true;
      saveMode();
      if (state == ST_HOME && changed) enterState(ST_HOME);
      Serial.println("E,MODE,PRODUCTION");
    }
    else {
      Serial.println("E,ERR,MODE");
    }
  }
  else if (!strcmp(cmd, "COUNTRESET")) {
    if (state == ST_READY || state == ST_HOME) {
      completedCycles = 0;
      completedPieces = 0;

      persistData();
      sendProduction();

      Serial.println("E,COUNTRESET");
    }
    else {
      Serial.println("E,ERR,BUSY");
    }
  }
  else if (!strcmp(cmd, "POTMODE")) {
    if (state == ST_HOME || state == ST_READY) {
      potMode = true;
      hmiTimes = false;
      Serial.println("E,MODE,POT");
    }
    else {
      Serial.println("E,ERR,BUSY");
    }
  }
  else if (!strcmp(cmd, "HMIMODE")) {
    if (state == ST_HOME || state == ST_READY) {
      potMode = false;
      hmiTimes = true;
      Serial.println("E,MODE,HMI");
    }
    else {
      Serial.println("E,ERR,BUSY");
    }
  }
  else if (!strncmp(cmd, "CFG,", 4)) {
    char *a = cmd + 4;
    char *b = strchr(a, ',');

    long v = 0;
    long f = 0;
    long t = targetPieces;
    long pc = piecesPerCycle;

    if (b) {
      *b++ = 0;

      char *c = strchr(b, ',');

      if (c) {
        *c++ = 0;

        char *d = strchr(c, ',');

        if (d) {
          *d++ = 0;
          t = atol(c);
          pc = atol(d);
        }
        else {
          t = atol(c);
        }
      }

      v = atol(a);
      f = atol(b);
    }

    if (v >= 1 && v <= 999 &&
        f >= 1 && f <= 999 &&
        t >= 0 && t <= 5000 &&
        pc >= 1 && pc <= 999) {

      if (!potMode) {
        formingTime = (unsigned long)v * 1000UL;
      }

      coolingTime = (unsigned long)f * 1000UL;
      targetPieces = t;
      piecesPerCycle = pc;

      hmiTimes = !potMode;

      persistData();
      sendProduction();

      Serial.println("E,CFG,OK");
    }
    else {
      Serial.println("E,ERR,CFG");
    }
  }
  else {
    Serial.println("E,ERR,CMD");
  }
}

void readHmi() {
  static char buf[40];
  static byte n = 0;

  while (Serial.available()) {
    char c = Serial.read();

    if (c == '\n' || c == '\r') {
      if (n) {
        buf[n] = 0;
        handleHmi(buf);
        n = 0;
      }
    }
    else if (n < sizeof(buf) - 1) {
      buf[n++] = c;
    }
    else {
      n = 0;
    }
  }
}

void sendStatus(unsigned long now) {
  static unsigned long last = 0;

  if (!statusNow && now - last < STATUS_PERIOD) return;

  statusNow = false;
  last = now;

  sendProduction();

  unsigned int mask = 0;

  for (byte i = 0; i < N_OUT; i++) {
    if (digitalRead(OUT_PIN[i]) == RELAY_ON) {
      mask |= (1U << i);
    }
  }

  Serial.print("S,");
  Serial.print(state);
  Serial.print(',');
  Serial.print(mask);
  Serial.print(',');
  Serial.print(active(IN_TEMP_READY) ? 1 : 0);
  Serial.print(',');
  Serial.println(faultCode);
}

void enterState(byte s) {
  state = s;
  stateStart = millis();
  soaking = false;
  settling = false;
  feedArmed = false;
}

void faultStop(byte code) {
  allOutputsOff();

  faultCode = code;
  modeLocked = true;

  enterState(ST_FAULT);

  Serial.print("E,FAULT,");
  Serial.println(code);
}

// ---------------- HOME helpers ----------------
bool isHome() {
  return active(IN_PLUG_UP) && active(IN_HEATER_OUT) &&
         active(IN_MOLD_DOWN) && active(IN_CLAMP_OPEN);
}

bool travelDone(unsigned long duration) {
  return millis() - stateStart >= duration;
}

// ---------------- Setup ----------------
void setup() {
  Serial.begin(9600);

  for (byte i = 0; i < N_OUT; i++) {
    digitalWrite(OUT_PIN[i], RELAY_OFF);
    pinMode(OUT_PIN[i], OUTPUT);
  }

  for (byte i = 0; i < N_IN; i++) {
    pinMode(
      IN_PIN[i],
      (i == IN_TEMP_READY && TEMP_READY_ACTIVE_HIGH) ? INPUT : INPUT_PULLUP
    );

    inRaw[i] = inAct[i] =
      (digitalRead(IN_PIN[i]) == IN_ACTIVE[i]);

    inTime[i] = millis();
  }

  loadData();

  byte last = journalLoad();
  jRun = (last == J_RUN);

  faultCode = F_NONE;

  if (!pSequence) {
    persistData();
  }

  if (jRun) {
    faultCode = F_POWER;
    modeLocked = true;
    enterState(ST_POWER_RECOVERY);
  }
  else {
    enterState(ST_HOME);
  }

  Serial.println("E,BOOT");
}

// ---------------- State: HOME ----------------
void handleHome(unsigned long now, unsigned long el, bool startEdge) {
  allOutputsOff();

  if (!modeChosen) {
    // No HMI yet: the physical START button starts homing, using the mode
    // last chosen on the HMI (PRODUCTION if none was ever chosen).
    if (startEdge) {
      byte m = EEPROM.read(MODE_ADDR);
      machineMode = (m == MODE_DRYRUN) ? MODE_DRYRUN : MODE_PRODUCTION;
      modeChosen = true;
      enterState(ST_HOME);
      Serial.println(machineMode == MODE_DRYRUN ? "E,MODE,DRYRUN" : "E,MODE,PRODUCTION");
    }
    return;
  }

  if (machineMode == MODE_DRYRUN) {
    if (el < DRY_HOME_STEP_MS) {
      relay(HEATER_MOVE_OUT, true);
    }
    else if (el < 2 * DRY_HOME_STEP_MS) {
      relay(MOLD_DOWN_SOL, true);
    }
    else if (el < 3 * DRY_HOME_STEP_MS) {
      relay(CLAMP_OPEN_SOL, true);
    }
    else {
      enterState(ST_READY);
    }
  }
  else {
    if (!active(IN_PLUG_UP)) {
      if (el > MOVE_TIMEOUT) {
        faultStop(F_PLUG_NOT_UP);
      }
    }
    else if (!active(IN_HEATER_OUT)) {
      relay(HEATER_MOVE_OUT, true);

      if (el > 2 * MOVE_TIMEOUT) {
        faultStop(F_HEATER_OUT);
      }
    }
    else if (!active(IN_MOLD_DOWN)) {
      relay(MOLD_DOWN_SOL, true);

      if (el > 3 * MOVE_TIMEOUT) {
        faultStop(F_MOLD_DOWN);
      }
    }
    else if (!active(IN_CLAMP_OPEN)) {
      relay(CLAMP_OPEN_SOL, true);

      if (el > 4 * MOVE_TIMEOUT) {
        faultStop(F_CLAMP_OPEN);
      }
    }
    else {
      enterState(ST_READY);
    }
  }

  return;
}

// ---------------- State: READY ----------------
void handleReady(unsigned long now, unsigned long el, bool startEdge) {
  allOutputsOff();
  modeLocked = false;

  if (machineMode == MODE_PRODUCTION && !isHome()) {
    enterState(ST_HOME);
    return;
  }

  if (startEdge || hmiStart) {
    hmiStart = false;

    if (machineMode == MODE_PRODUCTION &&
        targetPieces && completedPieces >= targetPieces) {
      Serial.println("E,TARGET");
      return;
    }

    bool plugUp =
      (machineMode == MODE_DRYRUN) || active(IN_PLUG_UP);

    if (!plugUp) {
      faultStop(F_PLUG_NOT_UP);
    }
    else {
      modeLocked = true;
      runFlag(true);
      enterState(ST_FEED);
    }
  }

  return;
}

// ---------------- State: FEED (roller motor) ----------------
void handleFeed(unsigned long now, unsigned long el, bool startEdge) {
  if (machineMode == MODE_PRODUCTION && !active(IN_CLAMP_OPEN)) {
    faultStop(F_CLAMP_OPEN);
    return;
  }

  relay(ROLLER_MOTOR, true);

  if (!active(IN_ROLLER)) {
    feedArmed = true;
  }

  if ((machineMode == MODE_DRYRUN && travelDone(ROLLER_TRAVEL_MS)) ||
      (machineMode == MODE_PRODUCTION && feedArmed && active(IN_ROLLER))) {
    relay(ROLLER_MOTOR, false);
    enterState(ST_CLAMP_SHEET);
  }
  else if (el > FEED_TIMEOUT) {
    faultStop(F_ROLLER);
  }

  return;
}

// ---------------- State: CLAMP SHEET ----------------
void handleClampSheet(unsigned long now, unsigned long el, bool startEdge) {
  relay(CLAMP_SOL, true);

  if ((machineMode == MODE_DRYRUN && travelDone(CLAMP_TRAVEL_MS)) ||
      (machineMode == MODE_PRODUCTION && active(IN_CLAMP_CLOSED))) {
    relay(CLAMP_SOL, false);
    enterState(ST_HEATER_POSITION);
  }
  else if (el > MOVE_TIMEOUT) {
    faultStop(F_CLAMP);
  }

  return;
}

// ---------------- State: HEATER POSITION ----------------
void handleHeaterPosition(unsigned long now, unsigned long el, bool startEdge) {
  relay(HEATER_MOVE_IN, true);

  if ((machineMode == MODE_DRYRUN && travelDone(HEATER_TRAVEL_MS)) ||
      (machineMode == MODE_PRODUCTION && active(IN_HEATER_IN))) {
    relay(HEATER_MOVE_IN, false);
    enterState(ST_HEATING);
  }
  else if (el > MOVE_TIMEOUT) {
    faultStop(F_HEATER_IN);
  }

  return;
}

// ---------------- State: HEATING ----------------
void handleHeating(unsigned long now, unsigned long el, bool startEdge) {
  if (machineMode == MODE_DRYRUN) {
    if (el >= DRY_SOAK_TIME) {
      enterState(ST_HEATER_RETRACT);
    }
  }
  else if (active(IN_TEMP_READY)) {
    if (!soaking) {
      soaking = true;
      soakStart = now;
    }
    else if (now - soakStart >= SOAK_TIME) {
      enterState(ST_HEATER_RETRACT);
    }
  }
  else {
    soaking = false;
  }

  if (state == ST_HEATING && el > HEAT_TIMEOUT) {
    faultStop(F_HEAT_TIMEOUT);
  }

  return;
}

// ---------------- State: HEATER RETRACT ----------------
void handleHeaterRetract(unsigned long now, unsigned long el, bool startEdge) {
  if (!settling) {
    relay(HEATER_MOVE_OUT, true);

    if ((machineMode == MODE_DRYRUN && travelDone(HEATER_TRAVEL_MS)) ||
        (machineMode == MODE_PRODUCTION && active(IN_HEATER_OUT))) {
      relay(HEATER_MOVE_OUT, false);
      settling = true;
      settleStart = now;
    }
    else if (el > MOVE_TIMEOUT) {
      faultStop(F_HEATER_OUT);
    }
  }
  else if (machineMode == MODE_PRODUCTION && !active(IN_HEATER_OUT)) {
    faultStop(F_HEATER_OUT);
  }
  else if (now - settleStart >= HEATER_SETTLE) {
    enterState(ST_MOLD_UP);
  }

  return;
}

// ---------------- State: MOLD UP ----------------
void handleMoldUp(unsigned long now, unsigned long el, bool startEdge) {
  relay(MOLD_UP_SOL, true);

  if ((machineMode == MODE_DRYRUN && travelDone(MOLD_TRAVEL_MS)) ||
      (machineMode == MODE_PRODUCTION && active(IN_MOLD_UP))) {
    relay(MOLD_UP_SOL, false);
    enterState(ST_MOLD_UP_CONFIRM);
  }
  else if (el > MOVE_TIMEOUT) {
    faultStop(F_MOLD_UP);
  }

  return;
}

// ---------------- State: MOLD UP CONFIRM ----------------
void handleMoldUpConfirm(unsigned long now, unsigned long el, bool startEdge) {
  if (machineMode == MODE_DRYRUN || active(IN_MOLD_UP)) {
    enterState(ST_PLUG_DOWN);
  }
  else {
    faultStop(F_MOLD_UP_LOST);
  }

  return;
}

// ---------------- State: PLUG DOWN ----------------
void handlePlugDown(unsigned long now, unsigned long el, bool startEdge) {
  plug(true);

  if ((machineMode == MODE_DRYRUN && travelDone(PLUG_TRAVEL_MS)) ||
      (machineMode == MODE_PRODUCTION && active(IN_PLUG_DOWN))) {
    enterState(ST_VACUUM_ON);
  }
  else if (el > MOVE_TIMEOUT) {
    faultStop(F_PLUG_DOWN);
  }

  return;
}

// ---------------- State: VACUUM ON ----------------
void handleVacuumOn(unsigned long now, unsigned long el, bool startEdge) {
  relay(VACUUM_PUMP, true);
  relay(VACUUM_SOL, true);

  enterState(ST_FORMING);
  return;
}

// ---------------- State: FORMING ----------------
void handleForming(unsigned long now, unsigned long el, bool startEdge) {
  plug(true);
  relay(VACUUM_PUMP, true);
  relay(VACUUM_SOL, true);

  if (el >= formingTime) {
    enterState(ST_PLUG_UP);
  }

  return;
}

// ---------------- State: PLUG UP ----------------
void handlePlugUp(unsigned long now, unsigned long el, bool startEdge) {
  plug(false);
  relay(VACUUM_PUMP, true);
  relay(VACUUM_SOL, true);

  if ((machineMode == MODE_DRYRUN && travelDone(PLUG_TRAVEL_MS)) ||
      (machineMode == MODE_PRODUCTION && active(IN_PLUG_UP))) {
    enterState(ST_VACUUM_OFF);
  }
  else if (el > MOVE_TIMEOUT) {
    faultStop(F_PLUG_UP);
  }

  return;
}

// ---------------- State: VACUUM OFF ----------------
void handleVacuumOff(unsigned long now, unsigned long el, bool startEdge) {
  relay(VACUUM_SOL, false);
  relay(VACUUM_PUMP, false);

  enterState(ST_COOLING);
  return;
}

// ---------------- State: COOLING ----------------
void handleCooling(unsigned long now, unsigned long el, bool startEdge) {
  if (el >= coolingTime) {
    if (machineMode == MODE_DRYRUN || active(IN_PLUG_UP)) {
      enterState(ST_MOLD_DOWN);
    }
    else {
      faultStop(F_PLUG_NOT_UP);
    }
  }

  return;
}

// ---------------- State: MOLD DOWN ----------------
void handleMoldDown(unsigned long now, unsigned long el, bool startEdge) {
  relay(MOLD_DOWN_SOL, true);

  if ((machineMode == MODE_DRYRUN && travelDone(MOLD_TRAVEL_MS)) ||
      (machineMode == MODE_PRODUCTION && active(IN_MOLD_DOWN))) {
    relay(MOLD_DOWN_SOL, false);
    enterState(ST_RELEASE);
  }
  else if (el > MOVE_TIMEOUT) {
    faultStop(F_MOLD_DOWN);
  }

  return;
}

// ---------------- State: RELEASE ----------------
void handleRelease(unsigned long now, unsigned long el, bool startEdge) {
  relay(RELEASE_SOL, true);

  if (el >= (machineMode == MODE_DRYRUN ? DRY_RELEASE_TIME : RELEASE_TIME)) {
    relay(RELEASE_SOL, false);
    enterState(ST_CLAMP_OPEN);
  }

  return;
}

// ---------------- State: CLAMP OPEN ----------------
void handleClampOpen(unsigned long now, unsigned long el, bool startEdge) {
  if (machineMode == MODE_PRODUCTION && !active(IN_MOLD_DOWN)) {
    faultStop(F_MOLD_NOT_DOWN);
    return;
  }

  relay(CLAMP_OPEN_SOL, true);

  if ((machineMode == MODE_DRYRUN && travelDone(CLAMP_TRAVEL_MS)) ||
      (machineMode == MODE_PRODUCTION && active(IN_CLAMP_OPEN))) {
    relay(CLAMP_OPEN_SOL, false);

    if (machineMode == MODE_PRODUCTION) {
      completedCycles++;
      completedPieces += piecesPerCycle;

      persistData();
      sendProduction();
    }

    enterState(ST_CYCLE_DONE);

    Serial.println("E,CYCLE");

    if (machineMode == MODE_PRODUCTION &&
        targetPieces && completedPieces >= targetPieces) {
      Serial.println("E,TARGET");
    }
  }
  else if (el > MOVE_TIMEOUT) {
    faultStop(F_CLAMP_OPEN);
  }

  return;
}

// ---------------- State: CYCLE DONE ----------------
void handleCycleDone(unsigned long now, unsigned long el, bool startEdge) {
  if (el >= DONE_DWELL) {
    runFlag(false);
    modeLocked = false;
    enterState(ST_READY);
  }

  return;
}

// ---------------- Fault and power recovery ----------------
void handleFault(unsigned long now, unsigned long el, bool startEdge) {
  allOutputsOff();
  relay(ALARM_BUZZER, true);
}

// ---------------- Main loop ----------------
void loop() {
  unsigned long now = millis();

  static bool startPrev = false;

  updateInputs(now);
  readHmi();
  sendStatus(now);

  bool startEdge = active(IN_START) && !startPrev;
  startPrev = active(IN_START);

  if (state != ST_READY) {
    hmiStart = false;
  }

  if (active(IN_ESTOP)) {
    if (state != ST_FAULT && state != ST_POWER_RECOVERY) {
      faultStop(F_ESTOP);
    }

    allOutputsOff();
    relay(ALARM_BUZZER, true);

    hmiStart = hmiStop = hmiEstop = false;
    return;
  }

  if (hmiEstop) {
    hmiEstop = false;

    if (state != ST_FAULT && state != ST_POWER_RECOVERY) {
      faultStop(F_HMI_ESTOP);
    }

    return;
  }

  if (active(IN_STOP) || hmiStop) {
    hmiStop = false;

    allOutputsOff();
    relay(ALARM_BUZZER, false);

    faultCode = F_NONE;

    runFlag(false);
    modeLocked = false;

    enterState(ST_HOME);
    return;
  }

  if (potMode) {
    formingTime = map(analogRead(TIME_POT), 0, 1023, 1000, 30000);
  }

  unsigned long el = now - stateStart;

  // if/else instead of switch (switch failed on the real Mega).
  if (state == ST_HOME) handleHome(now, el, startEdge);
  else if (state == ST_READY) handleReady(now, el, startEdge);
  else if (state == ST_FEED) handleFeed(now, el, startEdge);
  else if (state == ST_CLAMP_SHEET) handleClampSheet(now, el, startEdge);
  else if (state == ST_HEATER_POSITION) handleHeaterPosition(now, el, startEdge);
  else if (state == ST_HEATING) handleHeating(now, el, startEdge);
  else if (state == ST_HEATER_RETRACT) handleHeaterRetract(now, el, startEdge);
  else if (state == ST_MOLD_UP) handleMoldUp(now, el, startEdge);
  else if (state == ST_MOLD_UP_CONFIRM) handleMoldUpConfirm(now, el, startEdge);
  else if (state == ST_PLUG_DOWN) handlePlugDown(now, el, startEdge);
  else if (state == ST_VACUUM_ON) handleVacuumOn(now, el, startEdge);
  else if (state == ST_FORMING) handleForming(now, el, startEdge);
  else if (state == ST_PLUG_UP) handlePlugUp(now, el, startEdge);
  else if (state == ST_VACUUM_OFF) handleVacuumOff(now, el, startEdge);
  else if (state == ST_COOLING) handleCooling(now, el, startEdge);
  else if (state == ST_MOLD_DOWN) handleMoldDown(now, el, startEdge);
  else if (state == ST_RELEASE) handleRelease(now, el, startEdge);
  else if (state == ST_CLAMP_OPEN) handleClampOpen(now, el, startEdge);
  else if (state == ST_CYCLE_DONE) handleCycleDone(now, el, startEdge);
  else handleFault(now, el, startEdge);
}
