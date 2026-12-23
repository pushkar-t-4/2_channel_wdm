// FAST two-channel BER logger (Arduino Uno / Nano) - works together with ber_sweep_fast.py on the PC.
// Same fast method as ber_fast_v3 (Timer1 bit timing, quick 8-bit ADC, optional fast ADC, self-timing,
// late-bit detection), but instead of printing results it streams every raw reading to the PC,
// which saves one CSV per run and works out errors, BER, Q and crosstalk.
//
// Wiring (same as ber_link_2ch / ber_fast_v3):
//   Pin 9  -> RED laser driver control (through 1 kOhm)
//   Pin 10 -> GREEN laser driver control (through 1 kOhm)
//   A0     <- GREEN TIA output through 1 kOhm
//   A1     <- RED TIA output through 1 kOhm
//   GND    -> common ground. Nothing on AREF.  
//
// Don't type in the Serial Monitor with this sketch: close it and run ber_sweep_fast.py.
// Protocol (lines from the PC): r <rate>, n <bits>, m <1|2|3>, f <0|1>, c, g, p

const uint8_t RED_CH = 1;            // A1 = red TIA
const uint8_t GREEN_CH = 0;          // A0 = green TIA
const uint8_t RED = _BV(1);          // pin 9  = PB1
const uint8_t GRN = _BV(2);          // pin 10 = PB2
const uint16_t CHUNK = 300;

unsigned long bitRate = 10000;
unsigned long nBits = 100000;
uint8_t mode = 3;
bool adcFast = false;
uint8_t refBits = _BV(REFS0);
bool fineRange = false;
uint16_t postTicks = 44;

uint8_t outB[CHUNK];                 // laser bits; turned into "sent" bytes before sending
uint8_t vR[CHUNK], vG[CHUNK];

uint16_t lfsr[2];
const uint16_t SEED[2] = {0xACE1, 0x1F35};   // same PRBS-16 as ber_link_2ch
inline uint8_t nextBit(uint8_t ch) {
  uint16_t s = lfsr[ch];
  uint8_t b = ((s >> 0) ^ (s >> 2) ^ (s >> 3) ^ (s >> 5)) & 1;
  lfsr[ch] = (s >> 1) | ((uint16_t)b << 15);
  return b;
}

inline uint8_t fastRead(uint8_t ch) {
  ADMUX = refBits | _BV(ADLAR) | ch;
  ADCSRA |= _BV(ADSC);
  while (ADCSRA & _BV(ADSC)) {}
  return ADCH;
}

float readAvg(uint8_t ch, uint8_t n) {
  fastRead(ch);
  long s = 0;
  for (uint8_t i = 0; i < n; i++) s += fastRead(ch);
  return (float)s / n;
}

void setAdcSpeed(bool fast) {
  adcFast = fast;
  ADCSRA = fast ? (_BV(ADEN) | _BV(ADPS1)) : (_BV(ADEN) | _BV(ADPS1) | _BV(ADPS0));
  for (uint8_t i = 0; i < 8; i++) fastRead(0);
}

void setRange(bool fine) {
  fineRange = fine;
  refBits = fine ? (_BV(REFS1) | _BV(REFS0)) : _BV(REFS0);
  ADMUX = refBits | _BV(ADLAR);
  delay(20);
  for (uint8_t i = 0; i < 16; i++) fastRead(0);
}

inline void lasers(uint8_t red, uint8_t green) {
  uint8_t p = PORTB & ~(RED | GRN);
  if (red) p |= RED;
  if (green) p |= GRN;
  PORTB = p;
}

void measureLevels(float v[3][2]) {
  for (uint8_t s = 0; s < 3; s++) {
    lasers(s == 1, s == 2);
    delay(200);
    v[s][0] = readAvg(RED_CH, 64);
    v[s][1] = readAvg(GREEN_CH, 64);
  }
  lasers(0, 0);
}

// CAL <fine 0/1> <off red> <off green> <redOn red> <redOn green> <greenOn red> <greenOn green>  (8-bit counts)
void calibrate() {
  float v[3][2];
  setRange(true);
  measureLevels(v);
  if (v[1][0] > 245 || v[2][1] > 245) { setRange(false); measureLevels(v); }
  Serial.print(F("CAL ")); Serial.print(fineRange ? 1 : 0);
  for (uint8_t s = 0; s < 3; s++)
    for (uint8_t ch = 0; ch < 2; ch++) { Serial.print(' '); Serial.print(v[s][ch], 2); }
  Serial.println();
}

void fillBlock(uint16_t n, uint8_t m) {
  for (uint16_t i = 0; i < n; i++) {
    uint8_t b0 = nextBit(0), b1 = nextBit(1);
    outB[i] = ((m & 1) && b0 ? RED : 0) | ((m & 2) && b1 ? GRN : 0);
  }
}

// The timed part: switch lasers and store raw readings. Nothing else.
void acquire(uint16_t n, uint16_t period, uint16_t sampleAt, uint8_t base, uint16_t &late, uint16_t &worst) {
  late = 0; worst = 0;
  noInterrupts();
  uint16_t tStart = TCNT1 + 200;
  for (uint16_t i = 0; i < n; i++, tStart += period) {
    uint8_t o = base | outB[i];
    if ((int16_t)(TCNT1 - tStart) > 1) late++;
    while ((int16_t)(TCNT1 - tStart) < 0) {}
    PORTB = o;
    uint16_t tS = tStart + sampleAt;
    while ((int16_t)(TCNT1 - tS) < 0) {}
    ADMUX = refBits | _BV(ADLAR) | RED_CH;  ADCSRA |= _BV(ADSC);
    while (ADCSRA & _BV(ADSC)) {}
    vR[i] = ADCH;
    ADMUX = refBits | _BV(ADLAR) | GREEN_CH; ADCSRA |= _BV(ADSC);
    while (ADCSRA & _BV(ADSC)) {}
    vG[i] = ADCH;
    uint16_t used = TCNT1 - tS;
    if (used > worst) worst = used;
  }
  PORTB = base;
  interrupts();
}

uint16_t sampleFor(uint16_t period) {
  uint16_t s = period * 3 / 4;
  if (s + postTicks > period) s = (period > postTicks) ? period - postTicks : 0;
  return s;
}

void runAndStream() {
  uint16_t period = 2000000UL / bitRate;           // 0.5 us ticks
  uint8_t base = PORTB & ~(RED | GRN);
  uint16_t late, worst;
  // timing trial: measure how long the readings really take at this setting
  postTicks = adcFast ? 30 : 44;
  lfsr[0] = SEED[0]; lfsr[1] = SEED[1];
  fillBlock(CHUNK, mode);
  acquire(CHUNK, period, sampleFor(period), base, late, worst);
  if (late == 0) postTicks = worst + 6;
  uint16_t sampleAt = sampleFor(period);
  // RUN <rate> <period ticks> <sampleAt ticks> <bits> <postTicks> <fast> <fine>
  Serial.print(F("RUN ")); Serial.print(bitRate); Serial.print(' '); Serial.print(period); Serial.print(' ');
  Serial.print(sampleAt); Serial.print(' '); Serial.print(nBits); Serial.print(' '); Serial.print(postTicks);
  Serial.print(' '); Serial.print(adcFast ? 1 : 0); Serial.print(' '); Serial.println(fineRange ? 1 : 0);
  delay(200);                                      // short rest so every run starts from the same state
  lfsr[0] = SEED[0]; lfsr[1] = SEED[1];
  unsigned long done = 0;
  while (done < nBits) {
    uint16_t n = (nBits - done) < CHUNK ? (uint16_t)(nBits - done) : CHUNK;
    fillBlock(n, mode);
    acquire(n, period, sampleAt, base, late, worst);
    uint16_t check = 0;
    for (uint16_t i = 0; i < n; i++) {
      outB[i] = ((outB[i] & RED) ? 1 : 0) | ((outB[i] & GRN) ? 2 : 0);   // sent bits: bit0 red, bit1 green
      check += outB[i] + vR[i] + vG[i];
    }
    // CHUNK <n> <first bit index> <late bits> <worst reading time ticks> <checksum>, then n sent + n red + n green bytes
    Serial.print(F("CHUNK ")); Serial.print(n); Serial.print(' '); Serial.print(done); Serial.print(' ');
    Serial.print(late); Serial.print(' '); Serial.print(worst); Serial.print(' '); Serial.println(check);
    Serial.write(outB, n);
    Serial.write(vR, n);
    Serial.write(vG, n);
    Serial.flush();
    done += n;
  }
  Serial.println(F("DONE"));
}

void setup() {
  pinMode(9, OUTPUT);
  pinMode(10, OUTPUT);
  lasers(0, 0);
  TCCR1A = 0;
  TCCR1B = _BV(CS11);                              // Timer1: 0.5 us per tick
  TIMSK1 = 0;
  setAdcSpeed(false);
  setRange(true);
  Serial.begin(115200);
  delay(300);
  Serial.println(F("READY"));
}

void loop() {
  if (!Serial.available()) return;
  String line = Serial.readStringUntil('\n');
  line.trim();
  if (line.length() == 0) return;
  char cmd = line.charAt(0);
  long arg = line.length() > 2 ? line.substring(2).toInt() : 0;
  if (cmd == 'r') { bitRate = constrain(arg, 100, 100000); Serial.print(F("OK r ")); Serial.println(bitRate); }
  else if (cmd == 'n') { nBits = arg < 10 ? 10 : arg; Serial.print(F("OK n ")); Serial.println(nBits); }
  else if (cmd == 'm') { mode = (arg >= 1 && arg <= 3) ? arg : 3; Serial.print(F("OK m ")); Serial.println(mode); }
  else if (cmd == 'f') { setAdcSpeed(arg != 0); Serial.print(F("OK f ")); Serial.println(adcFast ? 1 : 0); }
  else if (cmd == 'c') calibrate();
  else if (cmd == 'g') runAndStream();
  else if (cmd == 'p') Serial.println(F("READY"));
}
