// JSON command protocol, identical on USB serial (one JSON object per line) and WebSocket.
// See firmware/PROTOCOL.md for the full command list.
#pragma once

#include <Arduino.h>

namespace protocol {

String handle(const String& line);   // returns the reply line (JSON)
String status();                     // status message (JSON), sent at 20 Hz to the UI

}  // namespace protocol
