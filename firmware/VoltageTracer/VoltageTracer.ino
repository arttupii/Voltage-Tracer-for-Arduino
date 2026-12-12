/*
 * VoltageTracer – firmware for the Voltage Tracer for Arduino shield (Uno / Nano, ATmega328P).
 *
 * After reset the board starts at 115200 baud, prints one text line
 * "VoltageTracer 1" and waits. Commands from the PC (one character):
 *   S = start streaming, X = stop
 *   P = pull-ups on D2..D9, p = pull-ups off
 *   B + speed = change the baud rate: B1 = 115200, B2 = 250000, B5 = 500000,
 *               BM = 1000000. The id line is printed again at the new speed.
 *
 * The ADC converts A0..A5 round-robin all the time (no blocking) and keeps the
 * latest value of each input in a table. While streaming, a 19-byte packet
 * (little-endian) is sent whenever the serial buffer has room, and right away
 * when a digital input changes:
 *   0xAA | micros (4) | A0..A5 (6 x 2) | D2..D9 bits (1) | XOR checksum (1)
 *
 * ADMUX always selects the external AREF (REFS1:0 = 00), so AVcc is never
 * connected to the AREF pin.
 */

const unsigned long START_BAUD = 115200;  // always after reset
const byte ANALOG_COUNT = 6;        // A0..A5

struct Packet {
  uint8_t  sync;       // 0xAA
  uint32_t timeUs;     // micros() when the packet was made
  uint16_t analog[6];  // latest A0..A5, 0..1023
  uint8_t  digital;    // D2 = bit 0 .. D9 = bit 7
  uint8_t  checksum;   // XOR of bytes 1..17
} __attribute__((packed));

Packet pkt = {0xAA};
bool streaming = false;
bool baudPending = false;  // 'B' received, speed character comes next
uint16_t latest[ANALOG_COUNT];  // newest conversion of each input
byte adcChannel = 0;
byte lastDigital;

// D2..D7 = PD2..PD7, D8..D9 = PB0..PB1  ->  bits 0..7
inline byte readDigital() {
  return (PIND >> 2) | ((PINB & 0x03) << 6);
}

void setPullups(bool on) {
  for (byte pin = 2; pin <= 9; pin++) pinMode(pin, on ? INPUT_PULLUP : INPUT);
}

void adcStart(byte ch) {
  ADMUX = ch;           // REFS1:0 = 00 -> external AREF, right-adjusted
  ADCSRA |= _BV(ADSC);  // start; ADSC clears itself when the conversion is done
}

void sendPacket(byte d) {
  pkt.timeUs = micros();
  pkt.digital = d;
  for (byte i = 0; i < ANALOG_COUNT; i++) pkt.analog[i] = latest[i];
  byte *b = (byte *)&pkt;
  byte x = 0;
  for (byte i = 1; i < sizeof(pkt) - 1; i++) x ^= b[i];
  pkt.checksum = x;
  Serial.write(b, sizeof(pkt));
  lastDigital = d;
}

void printId() {
  Serial.println(F("VoltageTracer 1"));
}

void changeBaud(char code) {
  unsigned long baud;
  switch (code) {
    case '1': baud = 115200; break;
    case '2': baud = 250000; break;   // 250k, 500k and 1M are exact from 16 MHz
    case '5': baud = 500000; break;
    case 'M': baud = 1000000; break;
    default: return;
  }
  Serial.flush();  // let pending bytes go out at the old speed
  Serial.end();
  Serial.begin(baud);
  printId();
}

void setup() {
  ADMUX = 0;            // external AREF before anything else (init() already enabled the ADC, prescaler 128)
  setPullups(false);
  Serial.begin(START_BAUD);
  printId();
  lastDigital = readDigital();
  adcStart(0);
}

void loop() {
  // ADC: store the finished conversion, start the next input
  if (!(ADCSRA & _BV(ADSC))) {
    latest[adcChannel] = ADC;
    if (++adcChannel >= ANALOG_COUNT) adcChannel = 0;
    adcStart(adcChannel);
  }

  if (Serial.available()) {
    char c = Serial.read();
    if (baudPending) {
      baudPending = false;
      changeBaud(c);
    } else switch (c) {
      case 'S': streaming = true; break;
      case 'X': streaming = false; break;
      case 'P': setPullups(true); break;
      case 'p': setPullups(false); break;
      case 'B': baudPending = true; break;
    }
  }
  if (!streaming) return;

  byte d = readDigital();
  if (d != lastDigital) {
    sendPacket(d);                                          // edge: right away
  } else if (Serial.availableForWrite() >= (int)(2 * sizeof(pkt))) {
    sendPacket(d);                                          // otherwise as fast as the link allows,
  }                                                         // leaving room for one edge packet
}
