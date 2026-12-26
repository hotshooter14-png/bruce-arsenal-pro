#pragma once

#include <Arduino.h>
#include <stdint.h>

// StickS3 onboard IR uses the ESP32-S3 RMT peripheral (RX=GPIO42, TX=GPIO46).
bool sticks3IrRmtInit(int rx_pin);
void sticks3IrRmtStop();
bool sticks3IrRmtStart();
bool sticks3IrRmtReadRaw(String &raw_data);
bool sticks3IrRmtTransmitRaw(int tx_pin, uint16_t carrier_hz, const String &raw_data, uint8_t repeats);

// True while the onboard IR receiver is initialized and needs EXT_5V power.
bool sticks3IrRmtPowerHold();
