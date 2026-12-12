/*
 * VoltageTracerFirmata – firmware for the Voltage Tracer for Arduino shield.
 *
 * Based on the AnalogFirmata example of the Firmata library (public domain):
 * analog inputs only, reported every 20 ms.
 *
 * Changes:
 * - analogReference(EXTERNAL) is set before any analogRead(). The shield ties
 *   AREF to 3.3 V; with the DEFAULT (AVcc) or INTERNAL reference the ATmega
 *   connects its own reference to the AREF pin, fighting the 3.3 V that the
 *   shield feeds to AREF through R1 (1 k). Reference ≈ 3.3 V × 32k / 33k ≈ 3.2 V.
 * - fixed firmware name "VoltageTracerFirmata" so the PC app can identify it
 * - no servo / PWM outputs
 * - digital inputs D2–D9: a port is reported (DIGITAL_MESSAGE) whenever one of
 *   its pins changes; SET_PIN_MODE selects INPUT or INPUT_PULLUP for these pins
 *
 * Requires the Firmata library (Arduino Library Manager).
 */
#include <Firmata.h>

#define FIRMWARE_NAME "VoltageTracerFirmata"
#define REPORT_INTERVAL_MS 20

static unsigned int analogInputsToReport = 0;  // bit per analog input
static unsigned long previousMillis;

// Digital inputs D2..D9 = Firmata port 0 (pins 0-7) bits 2-7 and port 1 (pins 8-15) bits 0-1
#define DIGITAL_FIRST 2
#define DIGITAL_LAST  9
static const byte digitalPortMask[2] = {0xFC, 0x03};
static bool reportDigitalPort[2] = {false, false};
static int lastDigitalPort[2] = {-1, -1};  // -1 = send on next check

void reportDigitalCallback(byte port, int value)
{
  if (port >= 2) return;
  reportDigitalPort[port] = value != 0;
  lastDigitalPort[port] = -1;  // report current state right away
}

void setPinModeCallback(byte pin, int mode)
{
  if (pin < DIGITAL_FIRST || pin > DIGITAL_LAST) return;  // analog pins and serial stay as they are
  if (mode == PIN_MODE_PULLUP) pinMode(pin, INPUT_PULLUP);
  else if (mode == INPUT)      pinMode(pin, INPUT);
}

static void checkDigitalInputs()
{
  for (byte port = 0; port < 2; port++) {
    if (!reportDigitalPort[port]) continue;
    byte value = readPort(port, digitalPortMask[port]);
    if (value != lastDigitalPort[port]) {
      lastDigitalPort[port] = value;
      Firmata.sendDigitalPort(port, value);
    }
  }
}

void reportAnalogCallback(byte pin, int value)
{
  if (pin >= TOTAL_ANALOG_PINS) return;
  if (value == 0) analogInputsToReport &= ~(1u << pin);
  else            analogInputsToReport |=  (1u << pin);
}

void setup()
{
  // Must come first: AREF is driven by the shield's 3.3 V.
  analogReference(EXTERNAL);

  Firmata.setFirmwareNameAndVersion(FIRMWARE_NAME,
                                    FIRMATA_FIRMWARE_MAJOR_VERSION,
                                    FIRMATA_FIRMWARE_MINOR_VERSION);
  for (byte pin = DIGITAL_FIRST; pin <= DIGITAL_LAST; pin++)
    pinMode(pin, INPUT);

  Firmata.attach(REPORT_ANALOG, reportAnalogCallback);
  Firmata.attach(REPORT_DIGITAL, reportDigitalCallback);
  Firmata.attach(SET_PIN_MODE, setPinModeCallback);
  Firmata.begin(57600);
  previousMillis = millis();
}

void loop()
{
  while (Firmata.available())
    Firmata.processInput();

  checkDigitalInputs();  // every loop pass, not only every 20 ms

  unsigned long now = millis();
  if (now - previousMillis >= REPORT_INTERVAL_MS) {
    previousMillis += REPORT_INTERVAL_MS;
    for (byte pin = 0; pin < TOTAL_ANALOG_PINS; pin++) {
      if (analogInputsToReport & (1u << pin)) {
        Firmata.sendAnalog(pin, analogRead(pin));
        checkDigitalInputs();  // keep edge latency low while the ADC is busy
      }
    }
  }
}
