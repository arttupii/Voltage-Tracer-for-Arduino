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
 * (little-endian) are sent back to back. D2..D9 use pin change interrupts:
 * every change is timestamped in the interrupt and gets its own packet:
 *   0xAA | micros (4) | A0..A5 (6 x 2) | D2..D9 bits (1) | XOR checksum (1)
 *
 * Packets are written straight to the UART data register (UDR0) from loop(),
 * one byte whenever it is free, so there is no transmit interrupt per byte.
 * Serial is only used for receiving commands and for the id line.
 *
 * ADMUX always selects the external AREF (REFS1:0 = 00), so AVcc is never
 * connected to the AREF pin.
 */

#include <util/atomic.h>

const unsigned long START_BAUD = 115200;  // always after reset
const byte ANALOG_COUNT = 6;              // A0..A5
const byte EDGE_QUEUE = 16;               // digital changes waiting for the UART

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
byte reportedDigital;            // D2..D9 state of the newest edge packet

// packet being sent through UDR0
Packet tx = {0xAA};
byte txPos = sizeof(Packet);    // == sizeof(Packet): nothing to send

// digital changes from the pin change interrupts, waiting for the UART
volatile unsigned long edgeTime[EDGE_QUEUE];
volatile byte edgeState[EDGE_QUEUE];
volatile byte edgeHead = 0, edgeCount = 0;
volatile byte isrDigital;        // last state seen by the interrupts

// D2..D7 = PD2..PD7, D8..D9 = PB0..PB1  ->  bits 0..7
static inline __attribute__((always_inline)) byte readDigital() {
  return (PIND >> 2) | ((PINB & 0x03) << 6);
}

// Pin change interrupts: D2..D7 = PCINT18..23 (port D), D8..D9 = PCINT0..1 (port B)
const byte PCINT_ON = _BV(PCIE2) | _BV(PCIE0);

void pushEdge(byte d) {
  byte i = (edgeHead + edgeCount) % EDGE_QUEUE;
  edgeTime[i] = micros();       // works with interrupts off (handles a pending timer0 overflow)
  edgeState[i] = d;
  edgeCount++;
}

void digitalChanged() {
  byte d = readDigital();
  if (d == isrDigital) return;  // other pins of the port, or already back
  isrDigital = d;
  pushEdge(d);
  // Queue full: the inputs change faster than the link can report. Switch the
  // interrupts off so they cannot starve loop() (UART, ADC, commands); loop()
  // turns them back on when the queue has room again.
  if (edgeCount >= EDGE_QUEUE) PCICR = 0;
}
ISR(PCINT2_vect) { digitalChanged(); }
ISR(PCINT0_vect) { digitalChanged(); }

void setPullups(bool on) {
  for (byte pin = 2; pin <= 9; pin++) pinMode(pin, on ? INPUT_PULLUP : INPUT);
}

void adcStart(byte ch) {
  ADMUX = ch;           // REFS1:0 = 00 -> external AREF, right-adjusted
  ADCSRA |= _BV(ADSC);  // start; ADSC clears itself when the conversion is done
}

// one byte to the UART if it is free
static inline __attribute__((always_inline)) void txService() {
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
  isrDigital = reportedDigital = readDigital();
  PCMSK2 = 0xFC;                    // D2..D7
  PCMSK0 = 0x03;                    // D8..D9
  // PCICR stays 0 until 'S': a fast signal can never block the commands
  adcStart(0);
}

void loop() {
  // own endless loop: skips the serialEventRun() check that Arduino's main() does between loop() calls
  for (;;) {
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
        case 'S':
          ATOMIC_BLOCK(ATOMIC_RESTORESTATE) {
            edgeCount = 0;
            isrDigital = reportedDigital = readDigital();
            PCIFR = _BV(PCIF2) | _BV(PCIF0);
            PCICR = PCINT_ON;
            streaming = true;
          }
          break;
        case 'X': streaming = false; PCICR = 0; break;
        case 'P': setPullups(true); break;
        case 'p': setPullups(false); break;
        case 'B': baudPending = true; break;
      }
    }
    if (!streaming) continue;

    txService();

    // next packet: queued edges first, otherwise a regular frame.
    // Regular frames carry the state of the newest edge already sent, so every
    // change reaches the PC first in its own packet with its own timestamp.
    if (txPos >= sizeof(Packet)) {
      unsigned long t;
      bool edge = false;
      ATOMIC_BLOCK(ATOMIC_RESTORESTATE) {
        if (edgeCount) {
          t = edgeTime[edgeHead];
          reportedDigital = edgeState[edgeHead];
          edgeHead = (edgeHead + 1) % EDGE_QUEUE;
          edgeCount--;
          edge = true;
        }
        // interrupts were switched off by a full queue: back on at half full,
        // and report the current state if it changed in the meantime
        if (!PCICR && edgeCount <= EDGE_QUEUE / 2) {
          byte d = readDigital();
          if (d != isrDigital) {
            isrDigital = d;
            pushEdge(d);
          }
          PCIFR = _BV(PCIF2) | _BV(PCIF0);
          PCICR = PCINT_ON;
        }
      }
      buildPacket(edge ? t : micros(), reportedDigital);
    }

  }
}
