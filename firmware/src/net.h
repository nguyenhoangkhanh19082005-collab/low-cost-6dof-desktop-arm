// Wi-Fi (own access point + optional home network), web server for the digital twin, WebSocket.
#pragma once

namespace net {

void begin();
void loop();   // HTTP + WebSocket service, 20 Hz status broadcast

}  // namespace net
