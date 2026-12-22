#include "net.h"

#include <ESPmDNS.h>
#include <LittleFS.h>
#include <WebServer.h>
#include <WebSocketsServer.h>
#include <WiFi.h>

#include "config.h"
#include "persist.h"
#include "protocol.h"

namespace net {
namespace {

WebServer g_http(cfg::kHttpPort);
WebSocketsServer g_ws(cfg::kWsPort);
uint32_t g_lastStatus = 0;

const char* contentType(const String& path) {
  if (path.endsWith(".html")) return "text/html; charset=utf-8";
  if (path.endsWith(".js")) return "text/javascript; charset=utf-8";
  if (path.endsWith(".css")) return "text/css; charset=utf-8";
  if (path.endsWith(".json")) return "application/json";
  if (path.endsWith(".svg")) return "image/svg+xml";
  if (path.endsWith(".png")) return "image/png";
  if (path.endsWith(".woff2")) return "font/woff2";
  // Not application/octet-stream: the core only adds "Content-Encoding: gzip" for other types.
  if (path.endsWith(".stl")) return "model/stl";
  return "application/octet-stream";
}

// Static files from LittleFS; a pre-compressed "<file>.gz" is served when present.
void serveFile() {
  String path = g_http.uri();
  if (path.endsWith("/")) path += "index.html";
  const char* type = contentType(path);
  String gz = path + ".gz";
  if (LittleFS.exists(gz)) {
    File f = LittleFS.open(gz, "r");
    g_http.sendHeader("Cache-Control", "max-age=86400");
    g_http.streamFile(f, type);   // the core adds "Content-Encoding: gzip" for .gz files
    f.close();
    return;
  }
  if (LittleFS.exists(path)) {
    File f = LittleFS.open(path, "r");
    g_http.streamFile(f, type);
    f.close();
    return;
  }
  g_http.send(404, "text/plain", "Not found. Upload the web UI, see firmware/README.md");
}

void onWs(uint8_t client, WStype_t type, uint8_t* payload, size_t len) {
  if (type == WStype_CONNECTED) {
    String s = protocol::status();
    g_ws.sendTXT(client, s);
  } else if (type == WStype_TEXT) {
    String reply = protocol::handle(String(reinterpret_cast<const char*>(payload), len));
    g_ws.sendTXT(client, reply);
  }
}

}  // namespace

void begin() {
  WiFi.mode(WIFI_AP_STA);
  WiFi.setHostname(cfg::kHostname);
  WiFi.softAP(cfg::kApSsid, cfg::kApPassword);
  String ssid, pass;
  persist::loadWifi(ssid, pass);
  if (ssid.length()) WiFi.begin(ssid.c_str(), pass.c_str());   // joins in the background
  MDNS.begin(cfg::kHostname);
  MDNS.addService("http", "tcp", cfg::kHttpPort);
  g_http.onNotFound(serveFile);
  g_http.begin();
  g_ws.begin();
  g_ws.onEvent(onWs);
}

void loop() {
  g_http.handleClient();
  g_ws.loop();
  const uint32_t now = millis();
  if (now - g_lastStatus >= cfg::kStatusPeriodMs && g_ws.connectedClients() > 0) {
    g_lastStatus = now;
    String s = protocol::status();
    g_ws.broadcastTXT(s);
  }
}

}  // namespace net
