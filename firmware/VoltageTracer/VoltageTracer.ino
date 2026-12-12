/*
 * VoltageTracer – firmware for the Voltage Tracer for Arduino shield on an
 * Arduino UNO R4 Minima (Renesas RA4M1, 48 MHz, native USB).
 *
 * Commands from the PC over USB serial (one character):
 *   ? = print the id line "VoltageTracer 2 R4 14" (protocol 2, board, ADC bits)
 *   S = start streaming, X = stop
 *   P = pull-ups on D2..D9, p = pull-ups off
 *
 * The ADC scans A0..A5 continuously in hardware (14 bits, external AREF) and the
 * latest results are read from its data registers. D2..D9 are polled from the
 * port input registers on every loop pass; a change is timestamped with micros()
 * and sent right away in its own packet. Regular frames go out at most every
 * FRAME_US microseconds. Packet (19 bytes, little-endian):
 *   0xAA | micros (4) | A0..A5 (6 x 2) | D2..D9 bits (1) | XOR checksum (1)
 *
 * Only D2, D3 and D8 have external interrupts on the Minima, so the digital
 * inputs are polled instead.
 */

const unsigned long FRAME_US = 100;  // regular frames: max 10 000 / s
const byte EDGE_QUEUE = 64;          // digital changes waiting for the USB buffer

// A0..A5 = P014, P000, P001, P002, P101, P100 = AN009, AN000, AN001, AN002, AN021, AN022
const byte ADC_CHANNEL[6] = {9, 0, 1, 2, 21, 22};

struct Packet {
  uint8_t  sync;       // 0xAA
  uint32_t timeUs;     // micros() of the sample / change
  uint16_t analog[6];  // latest A0..A5, 0..16383
  uint8_t  digital;    // D2 = bit 0 .. D9 = bit 7
  uint8_t  checksum;   // XOR of bytes 1..17
} __attribute__((packed));

bool streaming = false;
byte reportedDigital;  // state of the newest packet sent
byte lastDigital;      // state seen by the poll
unsigned long lastFrame;

unsigned long edgeTime[EDGE_QUEUE];
byte edgeState[EDGE_QUEUE];
byte edgeHead = 0, edgeCount = 0;

// D2 = P105, D3 = P104, D4 = P103, D5 = P102, D6 = P106, D7 = P107, D8 = P304, D9 = P303
static inline __attribute__((always_inline)) byte readDigital() {
  uint32_t p1 = R_PORT1->PIDR;
  uint32_t p3 = R_PORT3->PIDR;
  return (byte)(((p1 >> 5) & 1)         // D2
              | ((p1 >> 4) & 1) << 1    // D3
              | ((p1 >> 3) & 1) << 2    // D4
              | ((p1 >> 2) & 1) << 3    // D5
              | ((p1 >> 6) & 1) << 4    // D6
              | ((p1 >> 7) & 1) << 5    // D7
              | ((p3 >> 4) & 1) << 6    // D8
              | ((p3 >> 3) & 1) << 7);  // D9
}

void setPullups(bool on) {
  for (byte pin = 2; pin <= 9; pin++) pinMode(pin, on ? INPUT_PULLUP : INPUT);
}

void startAdcScan() {
  analogReference(AR_EXTERNAL);   // AREF (VREFH0) as the reference, before any conversion
  for (byte i = 0; i < 6; i++) {
    analogRead(A0 + i);           // the core puts the pin in analog mode and opens the ADC (14 bits)
  }
  R_ADC0->ADCSR = 0;              // stop
  R_ADC0->ADCER &= (uint16_t)~R_ADC0_ADCER_ACE_Msk;  // keep results after reading
  R_ADC0->ADANSA[0] = 0;
  R_ADC0->ADANSA[1] = 0;
  for (byte i = 0; i < 6; i++) {
    R_ADC0->ADANSA[ADC_CHANNEL[i] / 16] |= (uint16_t)(1u << (ADC_CHANNEL[i] % 16));
  }
  R_ADC0->ADCSR = (uint16_t)((2u << R_ADC0_ADCSR_ADCS_Pos) | R_ADC0_ADCSR_ADST_Msk);  // continuous scan, no interrupt
}

void sendPacket(unsigned long t, byte d) {
  Packet pkt;
  pkt.sync = 0xAA;
  pkt.timeUs = t;
  for (byte i = 0; i < 6; i++) pkt.analog[i] = R_ADC0->ADDR[ADC_CHANNEL[i]];
  pkt.digital = d;
  byte *b = (byte *)&pkt;
  byte x = 0;
  for (byte i = 1; i < sizeof(Packet) - 1; i++) x ^= b[i];
  pkt.checksum = x;
  Serial.write(b, sizeof(Packet));
  reportedDigital = d;
}

void setup() {
  setPullups(false);
  startAdcScan();
  Serial.begin(115200);  // speed is ignored by USB CDC
  lastDigital = reportedDigital = readDigital();
}

void loop() {
  // digital change: timestamp now, send as soon as there is room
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

  if (Serial.available()) {
    switch (Serial.read()) {
      case '?': Serial.println(F("VoltageTracer 2 R4 14")); break;
      case 'S':
        edgeCount = 0;
        lastDigital = reportedDigital = readDigital();
        lastFrame = micros();
        streaming = true;
        break;
      case 'X': streaming = false; break;
      case 'P': setPullups(true); break;
      case 'p': setPullups(false); break;
    }
  }
  if (!streaming) return;

  int room = Serial.availableForWrite();
  if (edgeCount && room >= (int)sizeof(Packet)) {
    // queued changes first, each with its own timestamp
    sendPacket(edgeTime[edgeHead], edgeState[edgeHead]);
    edgeHead = (byte)((edgeHead + 1) % EDGE_QUEUE);
    edgeCount--;
  } else if (!edgeCount && room >= (int)(2 * sizeof(Packet))) {
    unsigned long now = micros();
    if (now - lastFrame >= FRAME_US) {
      lastFrame += FRAME_US;
      if (now - lastFrame >= FRAME_US) lastFrame = now;  // fell behind: no catch-up burst
      sendPacket(now, reportedDigital);
    }
  }
}
