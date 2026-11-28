#pragma once

#if __has_include("WifiSettings.h")
#include "WifiSettings.h"
#endif

#ifndef TVC_TELEMETRY_AP_PASSWORD
#define TVC_TELEMETRY_AP_PASSWORD ""
#endif

#include <WiFi.h>
#include <cerrno>
#include <cstring>
#include <sys/socket.h>

namespace hw {

class WifiTelemetry {
 public:
  uint32_t publishedRevision = 0;
  uint32_t connectionId = 0;

  bool connected() const { return current.fd() >= 0; }

  int read() {
    if (!connected()) return -1;
    char byte;
    const int count = recv(current.fd(),&byte,1,MSG_DONTWAIT);
    if (count == 1) return static_cast<uint8_t>(byte);
    if (count == 0 || (errno != EAGAIN && errno != EWOULDBLOCK && errno != EINTR)) close();
    return -1;
  }

  void begin() {
    constexpr char password[] = TVC_TELEMETRY_AP_PASSWORD;
    if (sizeof(password) < 9 || sizeof(password) > 64) return;
    char name[24]{};
    snprintf(name,sizeof(name),"TVC-Observe-%04X",unsigned(ESP.getEfuseMac() & 0xffff));
    const IPAddress address{192,168,4,1};
    const IPAddress mask{255,255,255,0};
    if (!WiFi.mode(WIFI_AP) || !WiFi.softAPConfig(address,address,mask) ||
        !WiFi.softAP(name,password,1,0,2)) {
      WiFi.mode(WIFI_OFF);
      return;
    }
    server.begin();
    server.setNoDelay(true);
    active = static_cast<bool>(server);
    if (!active) WiFi.mode(WIFI_OFF);
  }

  bool canPublish() {
    return active && current.fd() >= 0 && sent == size;
  }

  void publish(const char *data, size_t bytes) {
    if (!canPublish() || bytes == 0 || bytes >= sizeof(frame)) return;
    memcpy(frame,data,bytes);
    sent = 0;
    size = bytes;
  }

  void poll(uint32_t now) {
    if (!active) return;
    if (current.fd() < 0) {
      if (now-lastAccept < 25) return;
      lastAccept = now;
      current = server.accept();
      if (current.fd() >= 0) ++connectionId;
      publishedRevision = 0;
      stalledSince = now;
      return;
    }
    const int fd = current.fd();
    if (sent == size) {
      stalledSince = now;
      return;
    }
    const int written = send(fd,frame+sent,size-sent,MSG_DONTWAIT);
    if (written > 0) {
      sent += size_t(written);
      stalledSince = now;
    } else if (now-stalledSince > 1000 ||
               (written < 0 && errno != EAGAIN && errno != EWOULDBLOCK && errno != EINTR)) {
      close();
    }
  }

 private:
  NetworkServer server{8767,1};
  NetworkClient current;
  char frame[2048]{};
  size_t size = 0, sent = 0;
  uint32_t lastAccept = 0, stalledSince = 0;
  bool active = false;

  void close() {
    current.stop();
    sent = size = 0;
  }
};

}  // namespace hw
