/*
 * bluetooth_debug.h - HC-05 Bluetoothデバッグモジュール
 */
#ifndef BLUETOOTH_DEBUG_H
#define BLUETOOTH_DEBUG_H

#include <Arduino.h>
#include <SoftwareSerial.h>

class BluetoothDebug {
public:
  BluetoothDebug(uint8_t rxPin, uint8_t txPin);

  void begin(unsigned long baud);

  // 文字列送信（改行付き）
  void send(const char *msg);

  // コマンド1文字読み取り（なければ0を返す）
  char readCommand();

private:
  SoftwareSerial _serial;
};

#endif // BLUETOOTH_DEBUG_H
