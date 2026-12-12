/*
 * VoltageTracer – firmware for the Voltage Tracer for Arduino shield (Uno / Nano, ATmega328P).
 *
 * After reset the board starts at 115200 baud, prints one text line
 * "VoltageTracer 1" and waits. Commands from the PC (one character):
 *   S = start streaming, X = stop
 *   P = pull-ups on D2..D9, p = pull-ups off
 *   B + speed = change the baud rate: B1 = 115200, B2 = 250000, B5 = 500000,
 *               BM = 1000000, BD = 2000000. The id line is printed again at the new speed.
 *
 * The ADC converts A0..A5 round-robin all the time (no blocking) and keeps the
 * latest value of each input in a table. While streaming, 19-byte packets
 * (little-endian) are sent back to back, and a digital change gets its own
 * packet with the time it was seen:
 *   0xAA | micros (4) | A0..A5 (6 x 2) | D2..D9 bits (1) | XOR checksum (1)
 *
 * Packets are written straight to the UART data register (UDR0) from loop(),
 * one byte whenever it is free, so there is no transmit interrupt per byte.
 * Serial is only used for receiving commands and for the id line.
 *
 * ADMUX always selects the external AREF (REFS1:0 = 00), so AVcc is never
 * connected to the AREF pin.
 */

const unsigned long START_BAUD = 115200;  // always after reset
const byte ANALOG_COUNT = 6;              // A0..A5
const byte EDGE_QUEUE = 8;                // digital changes waiting for the UART

struct Packet {
  uint8_t  sync;       // 0xAA
  uint32_t timeUs;     // micros() of the sample / edge
  uint16_t analog[6];  // latest A0..A5, 0..1023
  uint8_t  digital;    // D2 = bit 0 .. D9 = bit 7
  uint8_t  checksum;   // XOR of bytes 1..17
} __attribute__((packed));

bool streaming = false;
bool baudPending = false;       // 'B' received, speed character comes next
uint16_t latest[ANALOG_COUNT];  // newest conversion of each input
byte adcChannel = 0;
byte lastDigital;

// packet being sent through UDR0
Packet tx = {0xAA};
byte txPos = sizeof(Packet);    // == sizeof(Packet): nothing to send

// digital changes seen while a packet was going out
unsigned long edgeTime[EDGE_QUEUE];
byte edgeState[EDGE_QUEUE];
byte edgeHead = 0, edgeCount = 0;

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

// one byte to the UART if it is free
inline void txService() {
  if (txPos < sizeof(Packet) && (UCSR0A & _BV(UDRE0))) {
    UCSR0A = (UCSR0A & (_BV(U2X0) | _BV(MPCM0))) | _BV(TXC0);  // clear TXC0 (as HardwareSerial does)
    UDR0 = ((byte *)&tx)[txPos++];
  }
}

void buildPacket(unsigned long t, byte d) {
  tx.timeUs = t;
  tx.digital = d;
  for (byte i = 0; i < ANALOG_COUNT; i++) tx.analog[i] = latest[i];
  byte *b = (byte *)&tx;
  byte x = 0;
  for (byte i = 1; i < sizeof(Packet) - 1; i++) x ^= b[i];
  tx.checksum = x;
  txPos = 0;
}

void printId() {
  Serial.println(F("VoltageTracer 1"));
  Serial.flush();  // Serial's own transmit must be finished before loop() writes UDR0
}

void changeBaud(char code) {
  unsigned long baud;
  switch (code) {
    case '1': baud = 115200; break;
    case '2': baud = 250000; break;   // 250k, 500k, 1M and 2M are exact from 16 MHz
    case '5': baud = 500000; break;
    case 'M': baud = 1000000; break;
    case 'D': baud = 2000000; break;  // maximum of the ATmega328P (F_CPU / 8)
    default: return;
  }
  while (txPos < sizeof(Packet)) txService();  // finish the packet at the old speed
  while (!(UCSR0A & _BV(TXC0))) {}             // and wait until its last byte is out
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
  txService();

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

  // digital change: remember when it happened, send as soon as the UART is free
  byte d = readDigital();
  if (d != lastDigital) {
    lastDigital = d;
    if (edgeCount < EDGE_QUEUE) {
      byte i = (edgeHead + edgeCount) % EDGE_QUEUE;
      edgeTime[i] = micros();
      edgeState[i] = d;
      edgeCount++;
    }
  }

  txService();

  // next packet: queued edges first, otherwise a regular frame
  if (txPos >= sizeof(Packet)) {
    if (edgeCount) {
      buildPacket(edgeTime[edgeHead], edgeState[edgeHead]);
      edgeHead = (edgeHead + 1) % EDGE_QUEUE;
      edgeCount--;
    } else {
      buildPacket(micros(), lastDigital);
    }
  }
}
