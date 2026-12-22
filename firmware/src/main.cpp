// robot6dof firmware for the ESP32-S3.
//
//  * 6 servos driven by the LEDC peripheral at 50 Hz, closed-form kinematics on board
//  * JSON protocol on both USB Type-C ports (laptop, ROS 2) and WebSocket (Wi-Fi), see PROTOCOL.md
//  * power-loss recovery: the last commanded pose is kept in flash; after an unexpected power cut
//    the arm restarts holding that pose and waits for the operator (resume / park / dismiss)
#include <Arduino.h>

#include "config.h"
#include "net.h"
#include "protocol.h"
#include "robot.h"

// Port names differ between ESP32 Arduino core 2.x and 3.x, and with "USB CDC On Boot".
#if !ARDUINO_USB_MODE
#error "Set Tools > USB Mode to: Hardware CDC and JTAG"
#endif
#if ARDUINO_USB_CDC_ON_BOOT
#define UART_PORT Serial0
#else
#define UART_PORT Serial
#endif
#if ARDUINO_USB_CDC_ON_BOOT
#define USB_PORT Serial
#elif ESP_ARDUINO_VERSION_MAJOR >= 3
static HWCDC usbPort;   // core 3.x creates its own object only with "USB CDC On Boot"
#define USB_PORT usbPort
#else
#define USB_PORT USBSerial
#endif

namespace {

// One JSON command per line. Two USB links are served side by side: the "UART" Type-C port
// (USB-to-serial bridge) and the native "USB" Type-C port, so the laptop
// cable works in either socket. Wi-Fi keeps working at the same time.
struct SerialPort {
  Stream& io;
  const char* name;
  String line;
  bool status = false;    // {"cmd":"serial_status","on":true} streams status lines at 20 Hz
  uint32_t lastStatus = 0;
};

SerialPort g_ports[] = {{UART_PORT, "uart"}, {USB_PORT, "usb"}};

void controlTask(void*) {
  TickType_t wake = xTaskGetTickCount();
  const TickType_t period = pdMS_TO_TICKS(1000 / cfg::kControlHz);
  for (;;) {
    robot::controlTick();
    // After a long lock (flash write, soft start) carry on at 50 Hz, do not replay the missed frames
    // in a burst: that would make the arm lurch.
    if (xTaskGetTickCount() - wake > 2 * period) wake = xTaskGetTickCount();
    vTaskDelayUntil(&wake, period);
  }
}

void servicePort(SerialPort& p) {
  while (p.io.available()) {
    const char c = static_cast<char>(p.io.read());
    if (c == '\n' || c == '\r') {
      if (p.line.length()) {
        if (p.line.indexOf("\"serial_status\"") >= 0) {
          p.status = p.line.indexOf("true") >= 0;
          p.io.println("{\"t\":\"reply\",\"cmd\":\"serial_status\",\"ok\":true}");
        } else {
          p.io.println(protocol::handle(p.line));
        }
      }
      p.line = "";
    } else if (p.line.length() < 1024) {
      p.line += c;
    }
  }
  if (p.status && millis() - p.lastStatus >= cfg::kStatusPeriodMs) {
    p.lastStatus = millis();
    if (&p.io == &USB_PORT && !USB_PORT) {   // laptop unplugged or port closed
      p.status = false;
      return;
    }
    p.io.println(protocol::status());
  }
}

}  // namespace

void setup() {
  // Buffers hold whole JSON lines (a status line is about 500 bytes, a long program about 5 kB). The
  // default 256 bytes would truncate them on the native USB port.
  UART_PORT.setRxBufferSize(2048);
  UART_PORT.setTxBufferSize(2048);
  UART_PORT.begin(115200);
  USB_PORT.setRxBufferSize(2048);
  USB_PORT.setTxBufferSize(8192);
  USB_PORT.setTxTimeoutMs(0);   // never stall the main loop when no laptop is listening
  USB_PORT.begin();
  robot::begin();   // boot sequence incl. power-loss detection; servos are soft-started here
  xTaskCreatePinnedToCore(controlTask, "control", 8192, nullptr, configMAX_PRIORITIES - 2, nullptr, 1);
  net::begin();
  for (SerialPort& p : g_ports)
    p.io.printf("{\"t\":\"boot\",\"mode\":\"%s\",\"boot\":%u}\n", robot::modeName(robot::mode()),
                static_cast<unsigned>(robot::session().bootCount));
}

void loop() {
  robot::service();
  for (SerialPort& p : g_ports) servicePort(p);
  net::loop();
  delay(1);
}
