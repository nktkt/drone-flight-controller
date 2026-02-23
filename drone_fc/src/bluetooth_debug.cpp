/*
 * bluetooth_debug.cpp - HC-05 Bluetoothデバッグモジュール
 */

#include "bluetooth_debug.h"

BluetoothDebug::BluetoothDebug(uint8_t rxPin, uint8_t txPin)
  : _serial(rxPin, txPin) {
}

void BluetoothDebug::begin(unsigned long baud) {
  _serial.begin(baud);
}

void BluetoothDebug::send(const char *msg) {
  _serial.println(msg);
}

char BluetoothDebug::readCommand() {
  if (_serial.available()) {
    return _serial.read();
  }
  return 0;
}
