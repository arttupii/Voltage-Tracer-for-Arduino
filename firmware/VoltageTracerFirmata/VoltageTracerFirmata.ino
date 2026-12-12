/*
 * VoltageTracerFirmata – firmware for the Voltage Tracer for Arduino shield.
 *
 * Based on the AnalogFirmata example of the Firmata library (public domain):
 * analog inputs only, reported every 20 ms.
 *
 * Changes:
 * - analogReference(EXTERNAL) is set before any analogRead(). The shield ties
 *   AREF to 3.3 V; with the DEFAULT (AVcc) or INTERNAL reference the ATmega
 *   connects its own reference to the AREF pin, shorting it against 3.3 V.
 * - fixed firmware name "VoltageTracerFirmata" so the PC app can identify it
 * - no servo / PWM outputs
 *
 * Requires the Firmata library (Arduino Library Manager).
 */
#include <Firmata.h>

#define FIRMWARE_NAME "VoltageTracerFirmata"
#define REPORT_INTERVAL_MS 20

static unsigned int analogInputsToReport = 0;  // bit per analog input
static unsigned long previousMillis;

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
  Firmata.attach(REPORT_ANALOG, reportAnalogCallback);
  Firmata.begin(57600);
  previousMillis = millis();
}

void loop()
{
  while (Firmata.available())
    Firmata.processInput();

  unsigned long now = millis();
  if (now - previousMillis >= REPORT_INTERVAL_MS) {
    previousMillis += REPORT_INTERVAL_MS;
    for (byte pin = 0; pin < TOTAL_ANALOG_PINS; pin++) {
      if (analogInputsToReport & (1u << pin))
        Firmata.sendAnalog(pin, analogRead(pin));
    }
  }
}
