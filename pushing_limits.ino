// High-speed ONE-channel PRBS transmitter using the Uno's SPI hardware (for eye diagrams)
// Rates: 125k, 250k, 500k, 1M, 2M, 4M bit/s (the SPI hardware only does these steps)
//
// Whichever laser is wired to pin 11 sends data. Pins 9 and 10 are held LOW (that laser stays OFF).
//   RED test:   red control -> pin 11,  green control -> pin 10,  scope DISPLAY A (red TIA)
//   GREEN test: green control -> pin 11, red control -> pin 9,    scope DISPLAY B (green TIA)
//   Pin 13 (SCK) -> scope EXT TRIG = bit clock (rising edge at the start of every bit)
//   GND          -> common ground
// Power OFF before moving wires. Scope trigger: EXT, slope +, NORM.
//
// Pattern: PRBS-9 (x^9 + x^5 + 1), 511 bits, repeated continuously (8 periods stored = 511 bytes).
// The SPI hardware pauses for a fraction of a bit between bytes (both data and clock pause),
// so the eye stays aligned to the clock; you may see a few slightly longer bits.
//
// Serial Monitor: 115200 baud, line ending "Newline". Commands:
//   r <bits/s>   choose a rate (rounded to the nearest of 125000 ... 4000000), e.g. r 500000
//   s            start / stop sending
//   a            align: laser on pin 11 ON steady (send s to start data again)
//   ?            show settings
// It starts stopped. Type r 250000 then s. Typing a new rate stops sending; type s again.

const uint16_t NBYTES = 511;           // 8 x 511 bits = 4088 bits = 511 bytes
uint8_t pattern[NBYTES];

const unsigned long RATES[] = {125000, 250000, 500000, 1000000, 2000000, 4000000};
uint8_t rateIdx = 1;                    // 250 kbit/s to start
bool running = false;

void buildPattern() {
  uint16_t s = 0x1FF;                   // 9-bit PRBS register, any nonzero start
  for (uint16_t i = 0; i < NBYTES; i++) {
    uint8_t byte = 0;
    for (uint8_t k = 0; k < 8; k++) {
      uint8_t b = ((s >> 8) ^ (s >> 4)) & 1;   // taps for x^9 + x^5 + 1
      s = ((s << 1) | b) & 0x1FF;
      byte = (byte << 1) | b;           // MSB is sent first
    }
    pattern[i] = byte;
  }
}

void setSpiRate(uint8_t idx) {
  // SPI mode 1 (data changes on the rising clock edge), master, MSB first
  uint8_t spr = 0, x2 = 0;
  switch (idx) {
    case 0: spr = 3; x2 = 0; break;     // F/128 = 125 kHz
    case 1: spr = 2; x2 = 0; break;     // F/64  = 250 kHz
    case 2: spr = 2; x2 = 1; break;     // F/32  = 500 kHz
    case 3: spr = 1; x2 = 0; break;     // F/16  = 1 MHz
    case 4: spr = 1; x2 = 1; break;     // F/8   = 2 MHz
    case 5: spr = 0; x2 = 0; break;     // F/4   = 4 MHz
  }
  SPCR = _BV(SPE) | _BV(MSTR) | _BV(CPHA) | spr;
  if (x2) SPSR |= _BV(SPI2X); else SPSR &= ~_BV(SPI2X);
}

void laserSteady(bool on) {
  SPCR = 0;                             // SPI off: pin 11 becomes a normal output
  if (on) PORTB |= _BV(3); else PORTB &= ~_BV(3);
}

void showSettings() {
  Serial.print(running ? F("Sending at ") : F("Stopped. Rate "));
  Serial.print(RATES[rateIdx]); Serial.println(F(" bit/s, PRBS-9 on pin 11, clock on pin 13"));
}

// Sends the pattern continuously; returns when a Serial character arrives
void sendLoop() {
  setSpiRate(rateIdx);
  TIMSK0 &= ~_BV(TOIE0);                // pause millis() interrupt: fewer gaps
  uint16_t i = 1;
  uint8_t next = pattern[1];
  SPDR = pattern[0];
  for (;;) {
    while (!(SPSR & _BV(SPIF))) {}      // wait until the current byte is fully sent
    SPDR = next;                        // send the next byte straight away
    if (++i >= NBYTES) {
      i = 0;
      if (Serial.available()) break;    // check for a command once per pattern pass
    }
    next = pattern[i];
  }
  while (!(SPSR & _BV(SPIF))) {}
  laserSteady(false);
  TIMSK0 |= _BV(TOIE0);
}

char buf[20];
uint8_t len = 0;

void handle(char *line) {
  char cmd = line[0];
  long arg = atol(line + 1);
  if (cmd == 'r') {
    uint8_t best = 0;
    for (uint8_t k = 1; k < 6; k++)
      if (labs((long)RATES[k] - arg) < labs((long)RATES[best] - arg)) best = k;
    rateIdx = best;
    showSettings();
  } else if (cmd == 's') {
    running = !running;
    if (!running) laserSteady(false);
    showSettings();
  } else if (cmd == 'a') {
    running = false;
    laserSteady(true);
    Serial.println(F("Align mode: laser ON steady. Send s to start sending data."));
  } else if (cmd == '?') {
    showSettings();
  }
}

void readCommands() {
  while (Serial.available()) {
    char c = Serial.read();
    if (c == '\n' || c == '\r') {
      if (len) { buf[len] = 0; handle(buf); len = 0; }
    } else if (len < sizeof(buf) - 1) {
      buf[len++] = c;
    }
  }
}

void setup() {
  pinMode(10, OUTPUT); digitalWrite(10, LOW);   // SS must be an output for SPI master; that laser stays off
  pinMode(11, OUTPUT); digitalWrite(11, LOW);   // MOSI -> laser under test
  pinMode(13, OUTPUT);                          // SCK  -> scope clock
  pinMode(9, OUTPUT);  digitalWrite(9, LOW);    // that laser stays off
  buildPattern();
  Serial.begin(115200);
  Serial.println(F("SPI high-speed transmitter. Commands: r <rate>, s, a, ?"));
  showSettings();
}

void loop() {
  readCommands();
  if (running) {
    sendLoop();                         // returns as soon as you type something
    readCommands();
  }
}
