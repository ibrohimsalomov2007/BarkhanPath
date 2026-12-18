#if defined(ESP32)
#include "BarkhanPathEsp32.h"

#include <AsyncTCP.h>
#include <ESPAsyncWebServer.h>
#include <ESPmDNS.h>
#include <Preferences.h>
#include <WiFi.h>

#include <deque>
#include <mutex>
#include <string>

#include "../../web/WebUi.h"
#include "../../web/WebUiGz.h"

using namespace bp;

// The web server runs on its own task; messages are queued and handled in
// update() so all robot logic stays on the loop() task.
namespace {
AsyncWebServer* gServer = nullptr;
AsyncWebSocket* gWs = nullptr;
std::mutex gMutex;
struct Incoming {
  uint32_t client;
  std::string text;
};
std::deque<Incoming> gQueue;
std::string gRxBuf;
const char* kPrefsNs = "barkhanpath";

void pushMsg(uint32_t client, std::string text) {
  std::lock_guard<std::mutex> lock(gMutex);
  if (gQueue.size() < 32) gQueue.push_back({client, std::move(text)});
}

void onWsEvent(AsyncWebSocket*, AsyncWebSocketClient* client, AwsEventType type, void* arg, uint8_t* data,
               size_t len) {
  if (type == WS_EVT_CONNECT) {
    pushMsg(client->id(), "{\"t\":\"getConfig\"}");
  } else if (type == WS_EVT_DATA) {
    AwsFrameInfo* info = static_cast<AwsFrameInfo*>(arg);
    if (info->num != 0) return;
    if (info->index == 0) gRxBuf.clear();
    gRxBuf.append(reinterpret_cast<char*>(data), len);
    if (info->final && info->index + len == info->len) pushMsg(client->id(), gRxBuf);
  }
}
}  // namespace

BarkhanPath::BarkhanPath() : proto_(robot_, cfg_) {}
BarkhanPath::~BarkhanPath() { delete dt_; }

bool BarkhanPath::saveConfig() {
  JsonDocument doc;
  configToJson(cfg_, doc.to<JsonObject>());
  String s;
  serializeJson(doc, s);
  Preferences p;
  if (!p.begin(kPrefsNs, false)) return false;
  bool ok = p.putString("cfg", s) == s.length();
  p.end();
  return ok;
}

static void loadConfig(Config& cfg) {
  Preferences p;
  if (!p.begin(kPrefsNs, true)) return;
  String s = p.getString("cfg", "");
  p.end();
  if (s.length() == 0) return;
  JsonDocument doc;
  if (deserializeJson(doc, s)) {
    Serial.println("[Barkhan's Pathing] Saved settings are damaged, using defaults");
    return;
  }
  configFromJson(doc.as<JsonObjectConst>(), cfg);
}

bool BarkhanPath::begin(bool startWifi) {
  Serial.println();
  Serial.println("[Barkhan's Pathing] starting");
  loadConfig(cfg_);

  bool ok = true;
  IMotor* m[4] = {nullptr, nullptr, nullptr, nullptr};
  for (int i = 0; i < cfg_.motorCount(); ++i) {
    ok &= motors_[i].begin(cfg_.motors[i], cfg_.pwmFreq, cfg_.slowDecay);
    m[i] = &motors_[i];
  }
  if (cfg_.mecanum()) dt_ = new MecanumDrive(m[0], m[1], m[2], m[3]);
  else dt_ = new TankDrive(m[0], m[1], m[2], m[3]);

  IEncoder* e[3] = {nullptr, nullptr, nullptr};
  for (int i = 0; i < cfg_.encoderCount(); ++i) {
    ok &= enc_[i].begin(cfg_.loc.enc[i].pinA, cfg_.loc.enc[i].pinB);
    e[i] = &enc_[i];
  }
  singleL_ = cfg_.loc.type == LocalizerType::DriveEncoders && cfg_.loc.enc[0].pinB < 0;
  singleR_ = cfg_.loc.type == LocalizerType::DriveEncoders && cfg_.loc.enc[1].pinB < 0;
  IImu* imu = nullptr;
  if (cfg_.usesImu() && imu_.begin(cfg_.imu)) imu = &imu_;
  loc_.configure(cfg_.loc, e[0], e[1], e[2], imu, cfg_.imu.inverted);
  robot_.begin(&cfg_, dt_, &loc_, m);
  robot_.setEvents(&proto_);

  char ver[40];
  snprintf(ver, sizeof ver, "arduino-esp32 %d.%d.%d", ESP_ARDUINO_VERSION_MAJOR, ESP_ARDUINO_VERSION_MINOR,
           ESP_ARDUINO_VERSION_PATCH);
  proto_.setBoardInfo(ESP.getChipModel(), ver);
  proto_.setBroadcast([](const std::string& s) {
    if (gWs && gWs->count() > 0) gWs->textAll(s.c_str(), s.length());
  });
  proto_.setSaver([this](const Config&) { return saveConfig(); });
  proto_.setRebooter([this] { rebootAtMs_ = millis() + 600; });

  if (startWifi) startNetwork();
  return ok;
}

void BarkhanPath::startNetwork() {
  const WifiConfig& w = cfg_.wifi;
  WiFi.persistent(false);
  bool connected = false;
  if (w.mode == 1 && !w.ssid.empty()) {
    WiFi.mode(WIFI_STA);
    WiFi.setHostname(w.hostname.c_str());
    WiFi.begin(w.ssid.c_str(), w.password.c_str());
    Serial.printf("[Barkhan's Pathing] joining WiFi \"%s\"", w.ssid.c_str());
    uint32_t t0 = millis();
    while (WiFi.status() != WL_CONNECTED && millis() - t0 < 12000) {
      delay(250);
      Serial.print('.');
    }
    Serial.println();
    connected = WiFi.status() == WL_CONNECTED;
    if (connected) {
      WiFi.setSleep(false);
      addr_ = "http://" + WiFi.localIP().toString();
    } else {
      Serial.println("[Barkhan's Pathing] could not join, starting own network instead");
    }
  }
  if (!connected) {
    WiFi.mode(WIFI_AP);
    const char* pass = w.apPassword.length() >= 8 ? w.apPassword.c_str() : nullptr;
    WiFi.softAP(w.apSsid.c_str(), pass);
    addr_ = "http://" + WiFi.softAPIP().toString();
    Serial.printf("[Barkhan's Pathing] WiFi network \"%s\" (password: %s)\n", w.apSsid.c_str(), pass ? pass : "none");
  }
  if (MDNS.begin(w.hostname.c_str())) MDNS.addService("http", "tcp", 80);

  gServer = new AsyncWebServer(80);
  gWs = new AsyncWebSocket("/ws");
  gWs->onEvent(onWsEvent);
  gServer->addHandler(gWs);
  gServer->on("/", HTTP_GET, [](AsyncWebServerRequest* req) {
    // Send the compressed page (a third of the size) to every browser that
    // accepts it: far fewer packets to lose on a weak WiFi link.
    AsyncWebServerResponse* r;
    if (req->hasHeader("Accept-Encoding") && req->getHeader("Accept-Encoding")->value().indexOf("gzip") >= 0) {
      r = req->beginResponse(200, "text/html", kWebUiGz, kWebUiGzLen);
      r->addHeader("Content-Encoding", "gzip");
    } else {
      r = req->beginResponse(200, "text/html", reinterpret_cast<const uint8_t*>(kWebUi), sizeof(kWebUi) - 1);
    }
    r->addHeader("Cache-Control", "no-cache");
    req->send(r);
  });
  gServer->onNotFound([](AsyncWebServerRequest* req) { req->redirect("/"); });
  gServer->begin();
  netOn_ = true;
  Serial.printf("[Barkhan's Pathing] open %s  (or http://%s.local)\n", addr_.c_str(), w.hostname.c_str());
}

void BarkhanPath::processMessages() {
  for (int n = 0; n < 8; ++n) {
    Incoming m;
    {
      std::lock_guard<std::mutex> lock(gMutex);
      if (gQueue.empty()) return;
      m = std::move(gQueue.front());
      gQueue.pop_front();
    }
    std::string reply = proto_.handle(m.text);
    if (!reply.empty() && gWs) gWs->text(m.client, reply.c_str(), reply.length());
  }
}

void BarkhanPath::update() {
  if (netOn_) processMessages();
  // single-channel drive encoders can't sense direction: use the motor command
  if (singleL_) enc_[0].setDirectionHint((int8_t)signf(dt_->wheelPower(0)));
  if (singleR_) enc_[1].setDirectionHint((int8_t)signf(dt_->wheelPower(1)));
  robot_.update(micros());
  if (!netOn_) return;
  uint32_t now = millis();
  if (now - lastTelMs_ >= 50) {
    lastTelMs_ = now;
    if (gWs->count() > 0 && gWs->availableForWriteAll()) {
      std::string t = proto_.telemetryJson();
      gWs->textAll(t.c_str(), t.length());
    }
  }
  if (now - lastCleanMs_ >= 1000) {
    lastCleanMs_ = now;
    gWs->cleanupClients();
  }
  if (rebootAtMs_ && (int32_t)(now - rebootAtMs_) >= 0) {
    robot_.stop();
    ESP.restart();
  }
}

bool BarkhanPath::waitUntilDone(uint32_t timeoutMs) {
  uint32_t t0 = millis();
  update();
  while (robot_.busy()) {
    update();
    if (timeoutMs && millis() - t0 > timeoutMs) {
      robot_.stop();
      return false;
    }
    yield();
  }
  return true;
}

#endif
