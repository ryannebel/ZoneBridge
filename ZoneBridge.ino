#include "MatrixSerial.h"
#include "ControlPage.h"
#include "NamesPage.h"
#include "EthernetPage.h"
#include "Rs232Page.h"
#include "W5500Multicast.h"

#include <Arduino.h>
#include <ESP.h>
#include <WiFi.h>
#include <WiFiManager.h>
#include <ETH.h>
#include <SPI.h>
#include <WebServer.h>
#include <Preferences.h>
#include <ArduinoOTA.h>
#include <WiFiUdp.h>
#include <Audio.h>

#include <WebSocketsServer.h>
#define MATRIX_HAS_WEBSOCKET 1
#define MATRIX_ENABLE_DLNA_RENDERER 1


const char* OTA_HOSTNAME = "zonebridge";
const char* WIFI_PORTAL_SSID = "ZoneBridge-Setup";

static const uint8_t MATRIX_MAX_ZONES = 12;
static const uint8_t MATRIX_MAX_SOURCES = 18;
static const uint32_t MATRIX_ALL_SOURCES_MASK = (1UL << MATRIX_MAX_SOURCES) - 1UL;
static const int MATRIX_UART_RX_PIN = 17;
static const int MATRIX_UART_TX_PIN = 21;
static const uint32_t MATRIX_BAUD = 38400;
static const uint8_t ETH_PHY_ADDR = 1;
static const int ETH_SPI_CS_PIN = 14;
static const int ETH_SPI_IRQ_PIN = 10;
static const int ETH_SPI_RST_PIN = 9;
static const int ETH_SPI_SCK_PIN = 13;
static const int ETH_SPI_MISO_PIN = 12;
static const int ETH_SPI_MOSI_PIN = 11;

// Expose CS pin for W5500Multicast.h register-level access
const int g_w5500CsPin = ETH_SPI_CS_PIN;

#if MATRIX_ENABLE_DLNA_RENDERER
static const char* DLNA_DEVICE_TYPE = "urn:schemas-upnp-org:device:MediaRenderer:1";
static const char* DLNA_AVT_SERVICE = "urn:schemas-upnp-org:service:AVTransport:1";
static const char* DLNA_RC_SERVICE = "urn:schemas-upnp-org:service:RenderingControl:1";
static const char* DLNA_CM_SERVICE = "urn:schemas-upnp-org:service:ConnectionManager:1";
static const char* DLNA_DEFAULT_NAME_PREFIX = "ZoneBridge Streamer";
static const char* DLNA_MODEL_NAME = "ESP32 PCM5102";
static const uint16_t DLNA_SSDP_PORT = 1900;
static const IPAddress DLNA_SSDP_MULTICAST_IP(239, 255, 255, 250);
static const int PCM5102_I2S_BCLK_PIN = 40;
static const int PCM5102_I2S_LRCK_PIN = 42;
static const int PCM5102_I2S_DIN_PIN = 41;
static const uint8_t PCM5102_DEFAULT_VOLUME = 16;
#endif

struct EthernetConfig {
  bool dhcp = true;
  IPAddress ip = IPAddress(192, 168, 1, 50);
  IPAddress gateway = IPAddress(192, 168, 1, 1);
  IPAddress subnet = IPAddress(255, 255, 255, 0);
  IPAddress dns1 = IPAddress(8, 8, 8, 8);
  IPAddress dns2 = IPAddress(1, 1, 1, 1);
};

HardwareSerial MatrixUart(2);
MatrixSerial matrix(MatrixUart, MATRIX_MAX_ZONES);

WebServer server(80);
#if MATRIX_HAS_WEBSOCKET
WebSocketsServer ws(81);
#endif
Preferences prefs;
EthernetConfig ethernetConfig;
bool ethHasIp = false;
bool wifiHasIp = false;
bool ethStarted = false;

struct ZoneCache {
  bool known = false;
  bool powerOn = false;
  bool muteOn = false;
  bool dndOn = false;
  uint8_t input = 0;
  int8_t volumeDb = 0;
  int8_t trebleDb = 0;
  int8_t bassDb = 0;
  int8_t balanceDb = 0;
};

struct ZoneFieldHold {
  uint32_t inputUntilMs = 0;
  uint32_t volumeUntilMs = 0;
  uint32_t trebleUntilMs = 0;
  uint32_t bassUntilMs = 0;
};

static const uint32_t kStateHoldMs = 8000;

ZoneCache zoneState[MATRIX_MAX_ZONES + 1];
ZoneFieldHold zoneHold[MATRIX_MAX_ZONES + 1];
String zoneFullName[MATRIX_MAX_ZONES + 1];
String zoneShortName[MATRIX_MAX_ZONES + 1];
String sourceFullName[MATRIX_MAX_SOURCES + 1];
String sourceShortName[MATRIX_MAX_SOURCES + 1];
uint32_t zoneSourceVisibilityMask[MATRIX_MAX_ZONES + 1];

bool rs232Paused = false;
String rs232Log;
static const size_t kMaxRs232LogChars = 12000;

#if MATRIX_ENABLE_DLNA_RENDERER
Audio audio;
WiFiUDP ssdpUdp;
WiFiUDP ssdpNotifyUdp;
bool dlnaReady = false;
bool dlnaPaused = false;
bool ssdpListening = false;
uint8_t dlnaVolume = PCM5102_DEFAULT_VOLUME;
String dlnaUuid;
String dlnaCurrentUri;
String dlnaFriendlyName;
uint32_t lastSsdpNotifyMs = 0;
uint32_t lastSsdpBurstMs = 0;
static const uint32_t SSDP_NOTIFY_INTERVAL_MS = 30000;      // 30 seconds between announcements
static const uint32_t SSDP_NOTIFY_MAX_AGE_SEC = 1800;       // 30 minutes cache time
static const uint32_t SSDP_BURST_INTERVAL_MS = 120000;      // Send burst every 2 minutes
static const uint8_t SSDP_BURST_COUNT = 3;                  // Number of rapid announcements in burst
#endif

bool holdActive(uint32_t untilMs) {
  return static_cast<int32_t>(untilMs - millis()) > 0;
}

void appendRs232Log(const String& line);
String rs232BytesToHex(const uint8_t* data, size_t len);

void capturePausedRs232Rx() {
  uint8_t buffer[64] = {0};
  size_t count = 0;
  while (MatrixUart.available() > 0 && count < sizeof(buffer)) {
	const int c = MatrixUart.read();
	if (c < 0) {
	  break;
	}
	buffer[count++] = static_cast<uint8_t>(c);
  }

  if (count > 0) {
	appendRs232Log("[RX] " + rs232BytesToHex(buffer, count));
  }
}

String jsonEscape(const String& value);
bool parseZoneArg(uint8_t &zone);
bool parseSourceArg(uint8_t &source);
bool parseSourceMaskArg(uint32_t &mask);
bool parseIpArg(const String& name, IPAddress& out);
void sendJson(bool ok, const String &message);
void saveZoneNames(uint8_t zone);
void saveSourceNames(uint8_t source);
void saveZoneSourceVisibility(uint8_t zone);
void saveEthernetConfig();
void loadEthernetConfig();
bool connectEthernet(uint32_t timeoutMs);
bool connectWifi(uint32_t timeoutMs);
bool startWifiProvisioningPortal(uint32_t timeoutSec);
bool hasSavedWifiCredentials();
void connectNetwork();
void onNetworkEvent(WiFiEvent_t event);
void appendRs232Log(const String& line);
String rs232BytesToHex(const uint8_t* data, size_t len);
bool parseHexCommandString(const String& input, uint8_t* out, size_t& outLen, size_t maxLen, String& error);

#if MATRIX_ENABLE_DLNA_RENDERER
void initDlnaRenderer();
void loopDlnaRenderer();
void handleDlnaDescription();
void handleDlnaAvTransportControl();
void handleDlnaRenderingControl();
void handleDlnaConnectionControl();
void handleDlnaScpdAvTransport();
void handleDlnaScpdRendering();
void handleDlnaScpdConnection();
void handleDlnaEventSub();
void handleDlnaStatus();
void handleDlnaName();
void handleDlnaIcon();
void sendSsdpAlive();
void sendSsdpByebye();
#endif

uint32_t clampSourceMask(uint32_t mask) {
  return mask & MATRIX_ALL_SOURCES_MASK;
}

String shortName10(const String& value) {
  if (value.length() <= 10) {
	return value;
  }
  return value.substring(0, 10);
}

void appendRs232Log(const String& line) {
  const String entry = line + "\n";
  rs232Log += entry;
  if (rs232Log.length() > kMaxRs232LogChars) {
	rs232Log.remove(0, rs232Log.length() - kMaxRs232LogChars);
  }
}

String rs232BytesToHex(const uint8_t* data, size_t len) {
  String out;
  out.reserve(len * 3);
  for (size_t i = 0; i < len; ++i) {
	char b[4] = {0};
	snprintf(b, sizeof(b), "%02X", data[i]);
	if (i > 0) {
	  out += ' ';
	}
	out += b;
  }
  return out;
}

bool parseHexCommandString(const String& input, uint8_t* out, size_t& outLen, size_t maxLen, String& error) {
  outLen = 0;
  String token;

  auto flushToken = [&]() -> bool {
	if (token.length() == 0) {
	  return true;
	}

	String t = token;
	t.trim();
	token = "";
	if (t.length() == 0) {
	  return true;
	}

	if (t.startsWith("0x") || t.startsWith("0X")) {
	  t = t.substring(2);
	}

	if (t.length() == 0 || t.length() > 2) {
	  error = "Invalid byte token: " + t;
	  return false;
	}

	char* endPtr = nullptr;
	const long v = strtol(t.c_str(), &endPtr, 16);
	if (endPtr == t.c_str() || *endPtr != '\0' || v < 0 || v > 255) {
	  error = "Invalid hex byte: " + t;
	  return false;
	}

	if (outLen >= maxLen) {
	  error = "Too many bytes";
	  return false;
	}

	out[outLen++] = static_cast<uint8_t>(v);
	return true;
  };

  for (size_t i = 0; i < input.length(); ++i) {
	const char c = input[i];
	if (c == ' ' || c == ',' || c == '\n' || c == '\r' || c == '\t') {
	  if (!flushToken()) {
		return false;
	  }
	  continue;
	}
	token += c;
  }

  if (!flushToken()) {
	return false;
  }

  if (outLen == 0) {
	error = "No bytes provided";
	return false;
  }

  return true;
}

bool parseSourceArg(uint8_t &source) {
  if (!server.hasArg("source")) {
	return false;
  }
  int v = server.arg("source").toInt();
  if (v < 1 || v > MATRIX_MAX_SOURCES) {
	return false;
  }
  source = static_cast<uint8_t>(v);
  return true;
}

bool parseSourceMaskArg(uint32_t &mask) {
  if (!server.hasArg("mask")) {
	return false;
  }

  const String raw = server.arg("mask");
  char* endPtr = nullptr;
  const unsigned long parsed = strtoul(raw.c_str(), &endPtr, 10);
  if (endPtr == raw.c_str() || *endPtr != '\0') {
	return false;
  }

  mask = clampSourceMask(static_cast<uint32_t>(parsed));
  return true;
}

void handleApiNames() {
  String body = "{\"ok\":true,\"zones\":[";
  for (uint8_t zone = 1; zone <= MATRIX_MAX_ZONES; ++zone) {
	if (zone > 1) {
	  body += ",";
	}
	body += "{\"zone\":" + String(zone);
	body += ",\"full\":\"" + jsonEscape(zoneFullName[zone]) + "\"";
	body += ",\"short\":\"" + jsonEscape(zoneShortName[zone]) + "\"";
	body += ",\"sourceMask\":" + String(zoneSourceVisibilityMask[zone]) + "}";
  }
  body += "],\"sources\":[";
  for (uint8_t source = 1; source <= MATRIX_MAX_SOURCES; ++source) {
	if (source > 1) {
	  body += ",";
	}
	body += "{\"source\":" + String(source);
	body += ",\"full\":\"" + jsonEscape(sourceFullName[source]) + "\"";
	body += ",\"short\":\"" + jsonEscape(sourceShortName[source]) + "\"}";
  }
  body += "]}";
  server.send(200, "application/json", body);
}

void handleApiWifiClear() {
  WiFi.mode(WIFI_STA);
  WiFi.disconnect(true, true);
  WiFiManager wm;
  wm.resetSettings();

  server.send(200, "application/json", "{\"ok\":true,\"message\":\"wifi credentials cleared; restarting\"}");
  delay(250);
  ESP.restart();
}

void handleApiZoneNameByIndex() {
  uint8_t zone = 0;
  if (!parseZoneArg(zone)) {
	sendJson(false, "zone required");
	return;
  }

  String body = "{\"ok\":true,\"zone\":" + String(zone);
  body += ",\"full\":\"" + jsonEscape(zoneFullName[zone]) + "\"}";
  server.send(200, "application/json", body);
}

void handleApiSourceNameByIndex() {
  uint8_t source = 0;
  if (!parseSourceArg(source)) {
	sendJson(false, "source required");
	return;
  }

  String body = "{\"ok\":true,\"source\":" + String(source);
  body += ",\"full\":\"" + jsonEscape(sourceFullName[source]) + "\"}";
  server.send(200, "application/json", body);
}

void handleApiSetZoneName() {
  uint8_t zone = 0;
  if (!parseZoneArg(zone) || !server.hasArg("full") || !server.hasArg("short")) {
	sendJson(false, "zone, full and short required");
	return;
  }

  const String full = server.arg("full");
  const String shortValue = shortName10(server.arg("short"));
  const bool shortChanged = shortValue != zoneShortName[zone];

  zoneFullName[zone] = full;
  zoneShortName[zone] = shortValue;
  saveZoneNames(zone);

  if (shortChanged) {
	if (!matrix.setZoneName(zone, zoneShortName[zone].c_str())) {
	  sendJson(false, "saved but failed to write matrix zone short name");
	  return;
	}
  }

  sendJson(true, "ok");
}

void handleApiSetZoneSourceMask() {
  uint8_t zone = 0;
  uint32_t mask = 0;
  if (!parseZoneArg(zone) || !parseSourceMaskArg(mask)) {
	sendJson(false, "zone and mask required");
	return;
  }

  zoneSourceVisibilityMask[zone] = mask;
  saveZoneSourceVisibility(zone);
  sendJson(true, "ok");
}

void handleApiSetSourceName() {
  uint8_t source = 0;
  if (!parseSourceArg(source) || !server.hasArg("full") || !server.hasArg("short")) {
	sendJson(false, "source, full and short required");
	return;
  }

  const String full = server.arg("full");
  const String shortValue = shortName10(server.arg("short"));
  const bool shortChanged = shortValue != sourceShortName[source];

  sourceFullName[source] = full;
  sourceShortName[source] = shortValue;
  saveSourceNames(source);

  if (shortChanged) {
	bool ok = true;
	for (uint8_t zone = 1; zone <= MATRIX_MAX_ZONES; ++zone) {
	  if (!matrix.setSourceName(zone, source, sourceShortName[source].c_str())) {
		ok = false;
	  }
	  delay(8);
	}
	if (!ok) {
	  sendJson(false, "saved but failed to write one or more ZoneBridge source short names");
	  return;
	}
  }

  sendJson(true, "ok");
}

String jsonEscape(const String& value) {
  String out;
  out.reserve(value.length() + 8);
  for (size_t i = 0; i < value.length(); ++i) {
	const char c = value[i];
	switch (c) {
	case '\\': out += "\\\\"; break;
	case '"': out += "\\\""; break;
	case '\n': out += "\\n"; break;
	case '\r': out += "\\r"; break;
	case '\t': out += "\\t"; break;
	default: out += c; break;
	}
  }
  return out;
}

void prefsKey(char* out, size_t outLen, const char* prefix, uint8_t index) {
  snprintf(out, outLen, "%s%u", prefix, static_cast<unsigned>(index));
}

void saveZoneNames(uint8_t zone) {
  char key[8] = {0};
  prefsKey(key, sizeof(key), "zf", zone);
  prefs.putString(key, zoneFullName[zone]);
  prefsKey(key, sizeof(key), "zs", zone);
  prefs.putString(key, zoneShortName[zone]);
}

void saveSourceNames(uint8_t source) {
  char key[8] = {0};
  prefsKey(key, sizeof(key), "sf", source);
  prefs.putString(key, sourceFullName[source]);
  prefsKey(key, sizeof(key), "ss", source);
  prefs.putString(key, sourceShortName[source]);
}

void saveZoneSourceVisibility(uint8_t zone) {
  char key[8] = {0};
  prefsKey(key, sizeof(key), "zm", zone);
  prefs.putULong(key, static_cast<unsigned long>(clampSourceMask(zoneSourceVisibilityMask[zone])));
}

void loadNamesFromPrefs() {
  prefs.begin("zb-names", false);
  loadEthernetConfig();

  for (uint8_t zone = 1; zone <= MATRIX_MAX_ZONES; ++zone) {
	char key[8] = {0};
	const String defaultZone = String("Zone ") + zone;

	prefsKey(key, sizeof(key), "zf", zone);
	zoneFullName[zone] = prefs.getString(key, defaultZone);

	prefsKey(key, sizeof(key), "zs", zone);
	zoneShortName[zone] = shortName10(prefs.getString(key, defaultZone));

	prefsKey(key, sizeof(key), "zm", zone);
	zoneSourceVisibilityMask[zone] = clampSourceMask(static_cast<uint32_t>(prefs.getULong(key, static_cast<unsigned long>(MATRIX_ALL_SOURCES_MASK))));
  }

  for (uint8_t source = 1; source <= MATRIX_MAX_SOURCES; ++source) {
	char key[8] = {0};
	const String defaultSource = String("Input ") + source;

	prefsKey(key, sizeof(key), "sf", source);
	sourceFullName[source] = prefs.getString(key, defaultSource);

	prefsKey(key, sizeof(key), "ss", source);
	sourceShortName[source] = shortName10(prefs.getString(key, defaultSource));
  }
}

String zoneJson(uint8_t z) {
  String body = "{\"zone\":" + String(z);
  body += ",\"known\":" + String(zoneState[z].known ? "true" : "false");
  body += ",\"powerOn\":" + String(zoneState[z].powerOn ? "true" : "false");
  body += ",\"muteOn\":" + String(zoneState[z].muteOn ? "true" : "false");
  body += ",\"dndOn\":" + String(zoneState[z].dndOn ? "true" : "false");
  body += ",\"input\":" + String(zoneState[z].input);
  body += ",\"volumeDb\":" + String(zoneState[z].volumeDb);
  body += ",\"trebleDb\":" + String(zoneState[z].trebleDb);
  body += ",\"bassDb\":" + String(zoneState[z].bassDb);
  body += ",\"balanceDb\":" + String(zoneState[z].balanceDb);
  body += "}";
  return body;
}

void broadcastZone(uint8_t zone) {
  if (zone < 1 || zone > MATRIX_MAX_ZONES) {
	return;
  }
#if MATRIX_HAS_WEBSOCKET
  String payload = "{\"type\":\"zone\",\"data\":";
  payload += zoneJson(zone);
  payload += "}";
  ws.broadcastTXT(payload);
#endif
}

void broadcastInfo(const String &message) {
#if MATRIX_HAS_WEBSOCKET
  String payload = "{\"type\":\"info\",\"message\":\"" + message + "\"}";
  ws.broadcastTXT(payload);
#else
  (void)message;
#endif
}

bool parseZoneArg(uint8_t &zone) {
  if (!server.hasArg("zone")) {
	return false;
  }
  int v = server.arg("zone").toInt();
  if (v < 1 || v > MATRIX_MAX_ZONES) {
	return false;
  }
  zone = static_cast<uint8_t>(v);
  return true;
}

bool parseIntArg(const char *name, int &value) {
  if (!server.hasArg(name)) {
	return false;
  }
  value = server.arg(name).toInt();
  return true;
}

bool parseIpArg(const String& name, IPAddress& out) {
  if (!server.hasArg(name)) {
	return false;
  }
  return out.fromString(server.arg(name));
}

String ipToString(const IPAddress& ip) {
  return String(ip[0]) + "." + String(ip[1]) + "." + String(ip[2]) + "." + String(ip[3]);
}

void saveEthernetConfig() {
  prefs.putBool("edh", ethernetConfig.dhcp);
  prefs.putString("eip", ipToString(ethernetConfig.ip));
  prefs.putString("egw", ipToString(ethernetConfig.gateway));
  prefs.putString("esn", ipToString(ethernetConfig.subnet));
  prefs.putString("ed1", ipToString(ethernetConfig.dns1));
  prefs.putString("ed2", ipToString(ethernetConfig.dns2));
}

void loadEthernetConfig() {
  ethernetConfig.dhcp = prefs.getBool("edh", true);
  ethernetConfig.ip.fromString(prefs.getString("eip", "192.168.1.50"));
  ethernetConfig.gateway.fromString(prefs.getString("egw", "192.168.1.1"));
  ethernetConfig.subnet.fromString(prefs.getString("esn", "255.255.255.0"));
  ethernetConfig.dns1.fromString(prefs.getString("ed1", "8.8.8.8"));
  ethernetConfig.dns2.fromString(prefs.getString("ed2", "1.1.1.1"));
}

void sendJson(bool ok, const String &message) {
  String body = "{\"ok\":";
  body += ok ? "true" : "false";
  body += ",\"message\":\"";
  body += message;
  body += "\"}";
  server.send(ok ? 200 : 400, "application/json", body);
}

uint8_t commandChecksum(uint8_t zone, uint8_t command, uint8_t data) {
  return static_cast<uint8_t>(0x02 + 0x00 + zone + command + data);
}

String commandFrameHex(uint8_t zone, uint8_t command, uint8_t data) {
  char buffer[32] = {0};
  const uint8_t checksum = commandChecksum(zone, command, data);
  snprintf(buffer, sizeof(buffer), "02 00 %02X %02X %02X %02X", zone, command, data, checksum);
  return String(buffer);
}

uint8_t sourceSelectDataByte(uint8_t input) {
  if (input <= 12) {
	return static_cast<uint8_t>(0x0F + input);
  }
  return static_cast<uint8_t>(0x56 + input);
}

void sendJsonOkWithTx(const String& message, uint8_t zone, uint8_t command, uint8_t data) {
  String body = "{\"ok\":true,\"message\":\"" + message + "\"";
  body += ",\"txFrame\":\"" + commandFrameHex(zone, command, data) + "\"}";
  server.send(200, "application/json", body);
}

void sendJsonOkWithTxFollow(const String& message, uint8_t zone, uint8_t command, uint8_t data, uint8_t followCommand, uint8_t followData) {
  String body = "{\"ok\":true,\"message\":\"" + message + "\"";
  body += ",\"txFrame\":\"" + commandFrameHex(zone, command, data) + "\"";
  body += ",\"txFollowUp\":\"" + commandFrameHex(zone, followCommand, followData) + "\"}";
  server.send(200, "application/json", body);
}

void handleRoot() {
  server.send(200, "text/html", MATRIX_CONTROL_PAGE);
}

void handleEthernetPage() {
  server.send(200, "text/html", MATRIX_ETHERNET_PAGE);
}

void handleNamesPage() {
  server.send(200, "text/html", MATRIX_NAMES_PAGE);
}

void handleRs232Page() {
  server.send(200, "text/html", MATRIX_RS232_PAGE);
}

void handleApiEthernetSettings() {
  if (server.hasArg("dhcp")) {
	const String dhcpArg = server.arg("dhcp");
	ethernetConfig.dhcp = (dhcpArg == "1" || dhcpArg == "true");

	if (!ethernetConfig.dhcp) {
	  IPAddress ip;
	  IPAddress gateway;
	  IPAddress subnet;
	  if (!parseIpArg("ip", ip) || !parseIpArg("gateway", gateway) || !parseIpArg("subnet", subnet)) {
		sendJson(false, "ip, gateway, subnet required for static mode");
		return;
	  }
	  ethernetConfig.ip = ip;
	  ethernetConfig.gateway = gateway;
	  ethernetConfig.subnet = subnet;

	  IPAddress dns1;
	  if (parseIpArg("dns1", dns1)) {
		ethernetConfig.dns1 = dns1;
	  }
	  IPAddress dns2;
	  if (parseIpArg("dns2", dns2)) {
		ethernetConfig.dns2 = dns2;
	  }
	}

	saveEthernetConfig();
	server.send(200, "application/json", "{\"ok\":true,\"message\":\"saved; restarting\"}");
	delay(250);
	ESP.restart();
	return;
  }

  const String activeInterface = ethHasIp ? "ethernet" : (wifiHasIp ? "wifi" : "none");
  IPAddress currentIp = ethHasIp ? ETH.localIP() : WiFi.localIP();

  String body = "{\"ok\":true";
  body += ",\"active\":\"" + activeInterface + "\"";
  body += ",\"ethHasIp\":" + String(ethHasIp ? "true" : "false");
  body += ",\"wifiHasIp\":" + String(wifiHasIp ? "true" : "false");
  body += ",\"dhcp\":" + String(ethernetConfig.dhcp ? "true" : "false");
  body += ",\"ip\":\"" + ipToString(ethernetConfig.ip) + "\"";
  body += ",\"gateway\":\"" + ipToString(ethernetConfig.gateway) + "\"";
  body += ",\"subnet\":\"" + ipToString(ethernetConfig.subnet) + "\"";
  body += ",\"dns1\":\"" + ipToString(ethernetConfig.dns1) + "\"";
  body += ",\"dns2\":\"" + ipToString(ethernetConfig.dns2) + "\"";
  body += ",\"deviceIp\":\"" + ipToString(currentIp) + "\"";
  body += "}";
  server.send(200, "application/json", body);
}

void handleApiStatus() {
  String body = "{\"ok\":true,\"zones\":[";
  for (uint8_t z = 1; z <= MATRIX_MAX_ZONES; ++z) {
	if (z > 1) body += ",";
	body += zoneJson(z);
  }
  body += "]}";
  server.send(200, "application/json", body);
}

void handleCmdPower() {
  uint8_t zone = 0;
  if (!parseZoneArg(zone) || !server.hasArg("on")) {
	sendJson(false, "zone and on required");
	return;
  }
  bool on = server.arg("on") == "1";
	const uint8_t data = on ? 0x57 : 0x58;
  if (!matrix.powerZone(zone, on)) {
	sendJson(false, "command failed");
	return;
  }
	sendJsonOkWithTx("ok", zone, 0x04, data);
}

void handleCmdMute() {
  uint8_t zone = 0;
  if (!parseZoneArg(zone) || !server.hasArg("on")) {
	sendJson(false, "zone and on required");
	return;
  }
  bool on = server.arg("on") == "1";
	const uint8_t data = on ? 0x1E : 0x1F;
  if (!matrix.muteZone(zone, on)) {
	sendJson(false, "command failed");
	return;
  }
	sendJsonOkWithTx("ok", zone, 0x04, data);
}

void handleCmdDnd() {
  uint8_t zone = 0;
  if (!parseZoneArg(zone) || !server.hasArg("on")) {
	sendJson(false, "zone and on required");
	return;
  }
  bool on = server.arg("on") == "1";
	const uint8_t data = on ? 0x59 : 0x5A;
  if (!matrix.dndZone(zone, on)) {
	sendJson(false, "command failed");
	return;
  }
	sendJsonOkWithTx("ok", zone, 0x04, data);
}

void handleCmdInput() {
  uint8_t zone = 0;
  int input = 0;
  if (!parseZoneArg(zone) || !parseIntArg("input", input)) {
	sendJson(false, "zone and input required");
	return;
  }
	if (input < 1 || input > 18) {
	sendJson(false, "input must be 1..18");
	return;
  }
  const uint8_t inputByte = sourceSelectDataByte(static_cast<uint8_t>(input));
  if (!matrix.selectInput(zone, static_cast<uint8_t>(input))) {
	sendJson(false, "command failed");
	return;
  }

  zoneState[zone].known = true;
  zoneState[zone].input = static_cast<uint8_t>(input);
	zoneHold[zone].inputUntilMs = millis() + kStateHoldMs;
  broadcastZone(zone);

	sendJsonOkWithTx("ok", zone, 0x04, inputByte);
}

void handleCmdVolume() {
  uint8_t zone = 0;
	int value = 0;
  uint8_t level = 0;

  if (!parseZoneArg(zone)) {
	sendJson(false, "zone required");
	return;
  }

  if (server.hasArg("level")) {
	value = server.arg("level").toInt();
	if (value < 0 || value > 59) {
	  sendJson(false, "level must be 0..59");
	  return;
	}
	level = static_cast<uint8_t>(value);
  } else if (server.hasArg("db")) {
	value = server.arg("db").toInt();
	if (value > 0 || value < -59) {
	  sendJson(false, "db must be -59..0");
	  return;
	}
	level = static_cast<uint8_t>(-value);
  } else {
	sendJson(false, "level required");
	return;
  }

	const uint8_t dataByte = static_cast<uint8_t>(196 + level);
  if (dataByte < 0xC4 || dataByte > 0xFF) {
	sendJson(false, "internal volume byte range error");
	return;
  }

  if (!matrix.setVolumeDb(zone, level)) {
	sendJson(false, "command failed");
	return;
  }

  zoneState[zone].known = true;
  zoneState[zone].volumeDb = static_cast<int8_t>(static_cast<int>(level) - 60);
	zoneHold[zone].volumeUntilMs = millis() + kStateHoldMs;
  broadcastZone(zone);

  char hexByte[5] = {0};
  snprintf(hexByte, sizeof(hexByte), "%02X", dataByte);
	String body = "{\"ok\":true,\"message\":\"ok\",\"level\":" + String(level);
  body += ",\"dataByte\":" + String(dataByte);
  body += ",\"dataHex\":\"0x" + String(hexByte) + "\"";
  body += ",\"txFrame\":\"" + commandFrameHex(zone, 0x15, dataByte) + "\"";
  body += ",\"txFollowUp\":\"" + commandFrameHex(zone, 0x04, 0x1F) + "\"}";
  server.send(200, "application/json", body);
}

void handleCmdTreble() {
  uint8_t zone = 0;
  int value = 0;
  if (!parseZoneArg(zone) || !parseIntArg("db", value)) {
	sendJson(false, "zone and db required");
	return;
  }
	if (value < -10 || value > 10) {
	sendJson(false, "db must be -10..10");
	return;
  }
	const uint8_t data = static_cast<uint8_t>(static_cast<int8_t>(value));
  if (!matrix.setTrebleDb(zone, static_cast<int8_t>(value))) {
	sendJson(false, "command failed");
	return;
  }

  const uint8_t currentInput = zoneState[zone].input;
  if (currentInput < 1 || currentInput > 18) {
	sendJson(false, "treble set, but current source is unknown for follow-up");
	return;
  }
  if (!matrix.selectInput(zone, currentInput)) {
	sendJson(false, "treble set, but source follow-up failed");
	return;
  }

  zoneState[zone].known = true;
  zoneState[zone].trebleDb = static_cast<int8_t>(value);
	zoneHold[zone].trebleUntilMs = millis() + kStateHoldMs;
  broadcastZone(zone);

	sendJsonOkWithTxFollow("ok", zone, 0x17, data, 0x04, sourceSelectDataByte(currentInput));
}

void handleCmdBass() {
  uint8_t zone = 0;
  int value = 0;
  if (!parseZoneArg(zone) || !parseIntArg("db", value)) {
	sendJson(false, "zone and db required");
	return;
  }
	if (value < -10 || value > 10) {
	sendJson(false, "db must be -10..10");
	return;
  }
	const uint8_t data = static_cast<uint8_t>(static_cast<int8_t>(value));
  if (!matrix.setBassDb(zone, static_cast<int8_t>(value))) {
	sendJson(false, "command failed");
	return;
  }

  const uint8_t currentInput = zoneState[zone].input;
  if (currentInput < 1 || currentInput > 18) {
	sendJson(false, "bass set, but current source is unknown for follow-up");
	return;
  }
  if (!matrix.selectInput(zone, currentInput)) {
	sendJson(false, "bass set, but source follow-up failed");
	return;
  }

  zoneState[zone].known = true;
  zoneState[zone].bassDb = static_cast<int8_t>(value);
	zoneHold[zone].bassUntilMs = millis() + kStateHoldMs;
  broadcastZone(zone);

	sendJsonOkWithTxFollow("ok", zone, 0x18, data, 0x04, sourceSelectDataByte(currentInput));
}

void handleCmdBalance() {
  uint8_t zone = 0;
  int value = 0;
  if (!parseZoneArg(zone) || !parseIntArg("db", value)) {
	sendJson(false, "zone and db required");
	return;
  }
  if (!matrix.setBalanceDb(zone, static_cast<int8_t>(value))) {
	sendJson(false, "command failed");
	return;
  }
  sendJson(true, "ok");
}

void handleCmdQuery() {
  if (!matrix.queryAllZoneStatus()) {
	sendJson(false, "query failed");
	return;
  }
	sendJsonOkWithTx("ok", 0x00, 0x05, 0x00);
}

void handleApiRs232State() {
  if (server.hasArg("paused")) {
	const bool newPaused = (server.arg("paused") == "1" || server.arg("paused") == "true");
	if (newPaused != rs232Paused) {
	  rs232Paused = newPaused;
	  if (rs232Paused) {
		while (MatrixUart.available() > 0) {
		  MatrixUart.read();
		}
		appendRs232Log("[MODE] RS232 paused (auto communication stopped)");
	  } else {
		appendRs232Log("[MODE] RS232 resumed");
	  }
	}
  }

  String body = "{\"ok\":true,\"paused\":";
  body += rs232Paused ? "true" : "false";
  body += "}";
  server.send(200, "application/json", body);
}

void handleApiRs232Send() {
  if (!server.hasArg("bytes")) {
	sendJson(false, "bytes required");
	return;
  }

  uint8_t raw[128] = {0};
  size_t rawLen = 0;
  String error;
  if (!parseHexCommandString(server.arg("bytes"), raw, rawLen, sizeof(raw), error)) {
	sendJson(false, error);
	return;
  }

  const size_t written = MatrixUart.write(raw, rawLen);
  MatrixUart.flush();

  const String hex = rs232BytesToHex(raw, rawLen);
  appendRs232Log("[TX] " + hex);

  String body = "{\"ok\":";
  body += (written == rawLen) ? "true" : "false";
  body += ",\"written\":" + String(static_cast<unsigned>(written));
  body += ",\"length\":" + String(static_cast<unsigned>(rawLen));
  body += ",\"tx\":\"" + jsonEscape(hex) + "\"}";
  server.send((written == rawLen) ? 200 : 400, "application/json", body);
}

void handleApiRs232Log() {
  String body = "{\"ok\":true,\"paused\":";
  body += rs232Paused ? "true" : "false";
  body += ",\"log\":\"" + jsonEscape(rs232Log) + "\"}";
  server.send(200, "application/json", body);
}

void handleApiRs232LogClear() {
  rs232Log = "";
  sendJson(true, "cleared");
}

#if MATRIX_ENABLE_DLNA_RENDERER
IPAddress activeNetworkIp() {
  if (ethHasIp) {
	return ETH.localIP();
  }
  if (wifiHasIp) {
	return WiFi.localIP();
  }
  return IPAddress(0, 0, 0, 0);
}

String dlnaSoapValue(const String& xml, const char* tag) {
  const String openTag = String("<") + tag + ">";
  const String closeTag = String("</") + tag + ">";
  const int start = xml.indexOf(openTag);
  if (start < 0) {
	return "";
  }
  const int valueStart = start + openTag.length();
  const int end = xml.indexOf(closeTag, valueStart);
  if (end < 0) {
	return "";
  }
  return xml.substring(valueStart, end);
}

String decodeXmlEntities(String value) {
  value.replace("&amp;", "&");
  value.replace("&lt;", "<");
  value.replace("&gt;", ">");
  value.replace("&quot;", "\"");
  value.replace("&apos;", "'");
  return value;
}

String dlnaUdn() {
  return "uuid:" + dlnaUuid;
}

String dlnaTransportState() {
  if (dlnaCurrentUri.length() == 0) {
	return "STOPPED";
  }
  return dlnaPaused ? "PAUSED_PLAYBACK" : "PLAYING";
}

String dlnaBaseUrl() {
  const IPAddress ip = activeNetworkIp();
  return "http://" + ip.toString();
}

void sendDlnaActionResponse(const String& action, const String& serviceType, const String& innerXml) {
  String body = "<?xml version=\"1.0\" encoding=\"utf-8\"?>"
	"<s:Envelope xmlns:s=\"http://schemas.xmlsoap.org/soap/envelope/\" s:encodingStyle=\"http://schemas.xmlsoap.org/soap/encoding/\">"
	"<s:Body>";
  body += "<u:" + action + "Response xmlns:u=\"" + serviceType + "\">";
  body += innerXml;
  body += "</u:" + action + "Response></s:Body></s:Envelope>";
  server.sendHeader("Content-Type", "text/xml; charset=\"utf-8\"");
  server.sendHeader("EXT", "");
  server.send(200, "text/xml; charset=\"utf-8\"", body);
}

void sendDlnaFault(const String& message) {
  String body = "<?xml version=\"1.0\" encoding=\"utf-8\"?>"
	"<s:Envelope xmlns:s=\"http://schemas.xmlsoap.org/soap/envelope/\" s:encodingStyle=\"http://schemas.xmlsoap.org/soap/encoding/\">"
	"<s:Body>"
	"<s:Fault><faultcode>s:Client</faultcode><faultstring>UPnPError</faultstring>"
	"<detail><UPnPError xmlns=\"urn:schemas-upnp-org:control-1-0\"><errorCode>501</errorCode><errorDescription>";
  body += message;
  body += "</errorDescription></UPnPError></detail></s:Fault></s:Body></s:Envelope>";
  server.sendHeader("Content-Type", "text/xml; charset=\"utf-8\"");
  server.sendHeader("EXT", "");
  server.send(500, "text/xml; charset=\"utf-8\"", body);
}

void handleDlnaDescription() {
  static uint32_t requestCount = 0;
  requestCount++;

  const IPAddress clientIp = server.client().remoteIP();
  const uint16_t clientPort = server.client().remotePort();

  Serial.printf("DLNA: === Device Description Request #%u ===\n", requestCount);
  Serial.printf("DLNA: Client: %s:%d\n", clientIp.toString().c_str(), clientPort);
  Serial.printf("DLNA: User-Agent: %s\n", server.header("User-Agent").c_str());
  Serial.printf("DLNA: Host: %s\n", server.header("Host").c_str());
  Serial.printf("DLNA: URL: %s\n", server.uri().c_str());
  Serial.printf("DLNA: Method: %s\n", server.method() == HTTP_GET ? "GET" : "OTHER");

  const String base = dlnaBaseUrl();
  String xml = "<?xml version=\"1.0\" encoding=\"utf-8\"?>"
	"<root xmlns=\"urn:schemas-upnp-org:device-1-0\" xmlns:dlna=\"urn:schemas-dlna-org:device-1-0\">"
	"<specVersion><major>1</major><minor>0</minor></specVersion>"
	"<URLBase>" + base + "</URLBase>"
	"<device>"
	"<dlna:X_DLNADOC>DMR-1.50</dlna:X_DLNADOC>"
	"<deviceType>" + String(DLNA_DEVICE_TYPE) + "</deviceType>"
	"<friendlyName>" + dlnaFriendlyName + "</friendlyName>"
	"<manufacturer>ZoneBridge</manufacturer>"
	"<manufacturerURL>https://github.com/ryannebel/ZoneBridge</manufacturerURL>"
	"<modelDescription>ZoneBridge DLNA Media Renderer</modelDescription>"
	"<modelName>" + String(DLNA_MODEL_NAME) + "</modelName>"
	"<modelNumber>1.0</modelNumber>"
	"<modelURL>https://github.com/ryannebel/ZoneBridge</modelURL>"
	"<serialNumber>" + String(ESP.getEfuseMac(), HEX) + "</serialNumber>"
	"<UDN>" + dlnaUdn() + "</UDN>"
	"<UPC>000000000001</UPC>"
	"<iconList>"
	"<icon>"
	"<mimetype>image/png</mimetype>"
	"<width>48</width><height>48</height><depth>24</depth>"
	"<url>/dlna/icon.png</url>"
	"</icon>"
	"</iconList>"
	"<serviceList>"
	"<service>"
	"<serviceType>" + String(DLNA_AVT_SERVICE) + "</serviceType>"
	"<serviceId>urn:upnp-org:serviceId:AVTransport</serviceId>"
	"<controlURL>/dlna/control/avtransport</controlURL>"
	"<eventSubURL>/dlna/event/avtransport</eventSubURL>"
	"<SCPDURL>/dlna/scpd/avtransport.xml</SCPDURL>"
	"</service>"
	"<service>"
	"<serviceType>" + String(DLNA_RC_SERVICE) + "</serviceType>"
	"<serviceId>urn:upnp-org:serviceId:RenderingControl</serviceId>"
	"<controlURL>/dlna/control/rendering</controlURL>"
	"<eventSubURL>/dlna/event/rendering</eventSubURL>"
	"<SCPDURL>/dlna/scpd/rendering.xml</SCPDURL>"
	"</service>"
	"<service>"
	"<serviceType>" + String(DLNA_CM_SERVICE) + "</serviceType>"
	"<serviceId>urn:upnp-org:serviceId:ConnectionManager</serviceId>"
	"<controlURL>/dlna/control/connection</controlURL>"
	"<eventSubURL>/dlna/event/connection</eventSubURL>"
	"<SCPDURL>/dlna/scpd/connection.xml</SCPDURL>"
	"</service>"
	"</serviceList>"
	"<presentationURL>" + base + "/</presentationURL>"
	"</device></root>";
  server.sendHeader("Cache-Control", "max-age=1800");
  server.sendHeader("Content-Type", "text/xml; charset=\"utf-8\"");

  const size_t xmlLen = xml.length();
  Serial.printf("DLNA: Sending description (%d bytes)...\n", xmlLen);

  // Log first 200 chars of XML for debugging
  const String preview = xml.substring(0, min(200, (int)xmlLen));
  Serial.printf("DLNA: XML preview: %s...\n", preview.c_str());

  server.send(200, "text/xml; charset=\"utf-8\"", xml);
  Serial.printf("DLNA: Description sent successfully\n");
  Serial.printf("DLNA: ================================\n\n");
}

void handleDlnaAvTransportControl() {
  const String actionHeader = server.header("SOAPACTION");
  const String body = server.arg("plain");
  Serial.printf("DLNA AVT: %s\n", actionHeader.c_str());

  if (actionHeader.indexOf("#SetAVTransportURI") >= 0) {
	String uri = decodeXmlEntities(dlnaSoapValue(body, "CurrentURI"));
	uri.trim();
	if (uri.length() == 0) {
	  sendDlnaFault("CurrentURI required");
	  return;
	}
	if (!audio.connecttohost(uri.c_str())) {
	  sendDlnaFault("Unable to open URI");
	  return;
	}
	dlnaCurrentUri = uri;
	dlnaPaused = false;
	sendDlnaActionResponse("SetAVTransportURI", DLNA_AVT_SERVICE, "");
	return;
  }

  if (actionHeader.indexOf("#Play") >= 0) {
	if (dlnaCurrentUri.length() > 0) {
	  if (dlnaPaused && audio.isRunning()) {
		audio.pauseResume();
	  } else if (!audio.isRunning()) {
		if (!audio.connecttohost(dlnaCurrentUri.c_str())) {
		  sendDlnaFault("Unable to start stream");
		  return;
		}
	  }
	}
	dlnaPaused = false;
	sendDlnaActionResponse("Play", DLNA_AVT_SERVICE, "");
	return;
  }

  if (actionHeader.indexOf("#Pause") >= 0) {
	if (!dlnaPaused && audio.isRunning()) {
	  audio.pauseResume();
	}
	dlnaPaused = (dlnaCurrentUri.length() > 0);
	sendDlnaActionResponse("Pause", DLNA_AVT_SERVICE, "");
	return;
  }

  if (actionHeader.indexOf("#Stop") >= 0) {
	audio.stopSong();
	dlnaPaused = false;
	dlnaCurrentUri = "";
	sendDlnaActionResponse("Stop", DLNA_AVT_SERVICE, "");
	return;
  }

  if (actionHeader.indexOf("#GetTransportInfo") >= 0) {
	const String state = dlnaTransportState();
	const String info = "<CurrentTransportState>" + state + "</CurrentTransportState><CurrentTransportStatus>OK</CurrentTransportStatus><CurrentSpeed>1</CurrentSpeed>";
	sendDlnaActionResponse("GetTransportInfo", DLNA_AVT_SERVICE, info);
	return;
  }

  if (actionHeader.indexOf("#GetPositionInfo") >= 0) {
	const String info = "<Track>1</Track><TrackDuration>00:00:00</TrackDuration><TrackMetaData></TrackMetaData><TrackURI>" + dlnaCurrentUri + "</TrackURI><RelTime>00:00:00</RelTime><AbsTime>00:00:00</AbsTime><RelCount>0</RelCount><AbsCount>0</AbsCount>";
	sendDlnaActionResponse("GetPositionInfo", DLNA_AVT_SERVICE, info);
	return;
  }

  sendDlnaFault("Unsupported AVTransport action");
}

void handleDlnaRenderingControl() {
  const String actionHeader = server.header("SOAPACTION");
  const String body = server.arg("plain");
  Serial.printf("DLNA RC: %s\n", actionHeader.c_str());

  if (actionHeader.indexOf("#SetVolume") >= 0) {
	const int requested = dlnaSoapValue(body, "DesiredVolume").toInt();
	const int clampedPercent = constrain(requested, 0, 100);
	dlnaVolume = static_cast<uint8_t>(map(clampedPercent, 0, 100, 0, 21));
	audio.setVolume(dlnaVolume);
	sendDlnaActionResponse("SetVolume", DLNA_RC_SERVICE, "");
	return;
  }

  if (actionHeader.indexOf("#GetVolume") >= 0) {
	const int volPercent = map(dlnaVolume, 0, 21, 0, 100);
	const String payload = "<CurrentVolume>" + String(volPercent) + "</CurrentVolume>";
	sendDlnaActionResponse("GetVolume", DLNA_RC_SERVICE, payload);
	return;
  }

  if (actionHeader.indexOf("#SetMute") >= 0) {
	const String muteVal = dlnaSoapValue(body, "DesiredMute");
	const bool muted = (muteVal == "1" || muteVal.equalsIgnoreCase("true"));
	audio.setVolume(muted ? 0 : dlnaVolume);
	sendDlnaActionResponse("SetMute", DLNA_RC_SERVICE, "");
	return;
  }

  if (actionHeader.indexOf("#GetMute") >= 0) {
	const String payload = "<CurrentMute>0</CurrentMute>";
	sendDlnaActionResponse("GetMute", DLNA_RC_SERVICE, payload);
	return;
  }

  sendDlnaFault("Unsupported RenderingControl action");
}

void handleDlnaScpdAvTransport() {
  String xml = "<?xml version=\"1.0\" encoding=\"utf-8\"?>"
	"<scpd xmlns=\"urn:schemas-upnp-org:service-1-0\">"
	"<specVersion><major>1</major><minor>0</minor></specVersion>"
	"<actionList>"

	"<action><name>SetAVTransportURI</name>"
	"<argumentList>"
	"<argument><name>InstanceID</name><direction>in</direction><relatedStateVariable>A_ARG_TYPE_InstanceID</relatedStateVariable></argument>"
	"<argument><name>CurrentURI</name><direction>in</direction><relatedStateVariable>AVTransportURI</relatedStateVariable></argument>"
	"<argument><name>CurrentURIMetaData</name><direction>in</direction><relatedStateVariable>AVTransportURIMetaData</relatedStateVariable></argument>"
	"</argumentList></action>"

	"<action><name>Play</name>"
	"<argumentList>"
	"<argument><name>InstanceID</name><direction>in</direction><relatedStateVariable>A_ARG_TYPE_InstanceID</relatedStateVariable></argument>"
	"<argument><name>Speed</name><direction>in</direction><relatedStateVariable>TransportPlaySpeed</relatedStateVariable></argument>"
	"</argumentList></action>"

	"<action><name>Pause</name>"
	"<argumentList>"
	"<argument><name>InstanceID</name><direction>in</direction><relatedStateVariable>A_ARG_TYPE_InstanceID</relatedStateVariable></argument>"
	"</argumentList></action>"

	"<action><name>Stop</name>"
	"<argumentList>"
	"<argument><name>InstanceID</name><direction>in</direction><relatedStateVariable>A_ARG_TYPE_InstanceID</relatedStateVariable></argument>"
	"</argumentList></action>"

	"<action><name>GetTransportInfo</name>"
	"<argumentList>"
	"<argument><name>InstanceID</name><direction>in</direction><relatedStateVariable>A_ARG_TYPE_InstanceID</relatedStateVariable></argument>"
	"<argument><name>CurrentTransportState</name><direction>out</direction><relatedStateVariable>TransportState</relatedStateVariable></argument>"
	"<argument><name>CurrentTransportStatus</name><direction>out</direction><relatedStateVariable>TransportStatus</relatedStateVariable></argument>"
	"<argument><name>CurrentSpeed</name><direction>out</direction><relatedStateVariable>TransportPlaySpeed</relatedStateVariable></argument>"
	"</argumentList></action>"

	"<action><name>GetPositionInfo</name>"
	"<argumentList>"
	"<argument><name>InstanceID</name><direction>in</direction><relatedStateVariable>A_ARG_TYPE_InstanceID</relatedStateVariable></argument>"
	"<argument><name>Track</name><direction>out</direction><relatedStateVariable>CurrentTrack</relatedStateVariable></argument>"
	"<argument><name>TrackDuration</name><direction>out</direction><relatedStateVariable>CurrentTrackDuration</relatedStateVariable></argument>"
	"<argument><name>TrackMetaData</name><direction>out</direction><relatedStateVariable>CurrentTrackMetaData</relatedStateVariable></argument>"
	"<argument><name>TrackURI</name><direction>out</direction><relatedStateVariable>CurrentTrackURI</relatedStateVariable></argument>"
	"<argument><name>RelTime</name><direction>out</direction><relatedStateVariable>RelativeTimePosition</relatedStateVariable></argument>"
	"<argument><name>AbsTime</name><direction>out</direction><relatedStateVariable>AbsoluteTimePosition</relatedStateVariable></argument>"
	"<argument><name>RelCount</name><direction>out</direction><relatedStateVariable>RelativeCounterPosition</relatedStateVariable></argument>"
	"<argument><name>AbsCount</name><direction>out</direction><relatedStateVariable>AbsoluteCounterPosition</relatedStateVariable></argument>"
	"</argumentList></action>"

	"</actionList>"
	"<serviceStateTable>"
	"<stateVariable sendEvents=\"yes\"><name>TransportState</name><dataType>string</dataType></stateVariable>"
	"<stateVariable sendEvents=\"yes\"><name>TransportStatus</name><dataType>string</dataType></stateVariable>"
	"<stateVariable sendEvents=\"no\"><name>TransportPlaySpeed</name><dataType>string</dataType></stateVariable>"
	"<stateVariable sendEvents=\"no\"><name>AVTransportURI</name><dataType>string</dataType></stateVariable>"
	"<stateVariable sendEvents=\"no\"><name>AVTransportURIMetaData</name><dataType>string</dataType></stateVariable>"
	"<stateVariable sendEvents=\"no\"><name>CurrentTrack</name><dataType>ui4</dataType></stateVariable>"
	"<stateVariable sendEvents=\"no\"><name>CurrentTrackDuration</name><dataType>string</dataType></stateVariable>"
	"<stateVariable sendEvents=\"no\"><name>CurrentTrackMetaData</name><dataType>string</dataType></stateVariable>"
	"<stateVariable sendEvents=\"no\"><name>CurrentTrackURI</name><dataType>string</dataType></stateVariable>"
	"<stateVariable sendEvents=\"no\"><name>RelativeTimePosition</name><dataType>string</dataType></stateVariable>"
	"<stateVariable sendEvents=\"no\"><name>AbsoluteTimePosition</name><dataType>string</dataType></stateVariable>"
	"<stateVariable sendEvents=\"no\"><name>RelativeCounterPosition</name><dataType>i4</dataType></stateVariable>"
	"<stateVariable sendEvents=\"no\"><name>AbsoluteCounterPosition</name><dataType>i4</dataType></stateVariable>"
	"<stateVariable sendEvents=\"no\"><name>A_ARG_TYPE_InstanceID</name><dataType>ui4</dataType></stateVariable>"
	"</serviceStateTable>"
	"</scpd>";
  server.send(200, "text/xml; charset=\"utf-8\"", xml);
}

void handleDlnaScpdRendering() {
  String xml = "<?xml version=\"1.0\" encoding=\"utf-8\"?>"
	"<scpd xmlns=\"urn:schemas-upnp-org:service-1-0\">"
	"<specVersion><major>1</major><minor>0</minor></specVersion>"
	"<actionList>"

	"<action><name>SetVolume</name>"
	"<argumentList>"
	"<argument><name>InstanceID</name><direction>in</direction><relatedStateVariable>A_ARG_TYPE_InstanceID</relatedStateVariable></argument>"
	"<argument><name>Channel</name><direction>in</direction><relatedStateVariable>A_ARG_TYPE_Channel</relatedStateVariable></argument>"
	"<argument><name>DesiredVolume</name><direction>in</direction><relatedStateVariable>Volume</relatedStateVariable></argument>"
	"</argumentList></action>"

	"<action><name>GetVolume</name>"
	"<argumentList>"
	"<argument><name>InstanceID</name><direction>in</direction><relatedStateVariable>A_ARG_TYPE_InstanceID</relatedStateVariable></argument>"
	"<argument><name>Channel</name><direction>in</direction><relatedStateVariable>A_ARG_TYPE_Channel</relatedStateVariable></argument>"
	"<argument><name>CurrentVolume</name><direction>out</direction><relatedStateVariable>Volume</relatedStateVariable></argument>"
	"</argumentList></action>"

	"<action><name>SetMute</name>"
	"<argumentList>"
	"<argument><name>InstanceID</name><direction>in</direction><relatedStateVariable>A_ARG_TYPE_InstanceID</relatedStateVariable></argument>"
	"<argument><name>Channel</name><direction>in</direction><relatedStateVariable>A_ARG_TYPE_Channel</relatedStateVariable></argument>"
	"<argument><name>DesiredMute</name><direction>in</direction><relatedStateVariable>Mute</relatedStateVariable></argument>"
	"</argumentList></action>"

	"<action><name>GetMute</name>"
	"<argumentList>"
	"<argument><name>InstanceID</name><direction>in</direction><relatedStateVariable>A_ARG_TYPE_InstanceID</relatedStateVariable></argument>"
	"<argument><name>Channel</name><direction>in</direction><relatedStateVariable>A_ARG_TYPE_Channel</relatedStateVariable></argument>"
	"<argument><name>CurrentMute</name><direction>out</direction><relatedStateVariable>Mute</relatedStateVariable></argument>"
	"</argumentList></action>"

	"</actionList>"
	"<serviceStateTable>"
	"<stateVariable sendEvents=\"yes\"><name>Volume</name><dataType>ui2</dataType></stateVariable>"
	"<stateVariable sendEvents=\"yes\"><name>Mute</name><dataType>boolean</dataType></stateVariable>"
	"<stateVariable sendEvents=\"no\"><name>A_ARG_TYPE_InstanceID</name><dataType>ui4</dataType></stateVariable>"
	"<stateVariable sendEvents=\"no\"><name>A_ARG_TYPE_Channel</name><dataType>string</dataType></stateVariable>"
	"</serviceStateTable>"
	"</scpd>";
  server.send(200, "text/xml; charset=\"utf-8\"", xml);
}

void handleDlnaScpdConnection() {
  String xml = "<?xml version=\"1.0\" encoding=\"utf-8\"?>"
	"<scpd xmlns=\"urn:schemas-upnp-org:service-1-0\">"
	"<specVersion><major>1</major><minor>0</minor></specVersion>"
	"<actionList>"
	"<action><name>GetProtocolInfo</name>"
	"<argumentList>"
	"<argument><name>Source</name><direction>out</direction><relatedStateVariable>SourceProtocolInfo</relatedStateVariable></argument>"
	"<argument><name>Sink</name><direction>out</direction><relatedStateVariable>SinkProtocolInfo</relatedStateVariable></argument>"
	"</argumentList></action>"
	"<action><name>GetCurrentConnectionIDs</name>"
	"<argumentList>"
	"<argument><name>ConnectionIDs</name><direction>out</direction><relatedStateVariable>CurrentConnectionIDs</relatedStateVariable></argument>"
	"</argumentList></action>"
	"</actionList>"
	"<serviceStateTable>"
	"<stateVariable sendEvents=\"yes\"><name>SourceProtocolInfo</name><dataType>string</dataType></stateVariable>"
	"<stateVariable sendEvents=\"yes\"><name>SinkProtocolInfo</name><dataType>string</dataType></stateVariable>"
	"<stateVariable sendEvents=\"yes\"><name>CurrentConnectionIDs</name><dataType>string</dataType></stateVariable>"
	"</serviceStateTable>"
	"</scpd>";
  server.send(200, "text/xml; charset=\"utf-8\"", xml);
}

void handleDlnaConnectionControl() {
  const String actionHeader = server.header("SOAPACTION");
  Serial.printf("DLNA CM: %s\n", actionHeader.c_str());

  if (actionHeader.indexOf("#GetProtocolInfo") >= 0) {
	// Declare supported audio formats
	const String sinkInfo = "http-get:*:audio/mpeg:*,"
	  "http-get:*:audio/mp3:*,"
	  "http-get:*:audio/wav:*,"
	  "http-get:*:audio/x-wav:*,"
	  "http-get:*:audio/flac:*,"
	  "http-get:*:audio/x-flac:*,"
	  "http-get:*:audio/aac:*,"
	  "http-get:*:audio/mp4:*,"
	  "http-get:*:audio/ogg:*,"
	  "http-get:*:audio/L16;rate=44100;channels=2:*,"
	  "http-get:*:audio/L16;rate=48000;channels=2:*";
	const String payload = "<Source></Source><Sink>" + sinkInfo + "</Sink>";
	sendDlnaActionResponse("GetProtocolInfo", DLNA_CM_SERVICE, payload);
	return;
  }

  if (actionHeader.indexOf("#GetCurrentConnectionIDs") >= 0) {
	const String payload = "<ConnectionIDs>0</ConnectionIDs>";
	sendDlnaActionResponse("GetCurrentConnectionIDs", DLNA_CM_SERVICE, payload);
	return;
  }

  sendDlnaFault("Unsupported ConnectionManager action");
}

void handleDlnaEventSub() {
	// Generate a unique subscription ID
	static uint32_t subscriptionCounter = 0;
	subscriptionCounter++;

	char sidBuffer[40];
	snprintf(sidBuffer, sizeof(sidBuffer), "uuid:%08x-%04x-%04x-%04x-%08x%04x",
		static_cast<uint32_t>(ESP.getEfuseMac() & 0xFFFFFFFF),
		static_cast<uint16_t>(subscriptionCounter & 0xFFFF),
		static_cast<uint16_t>(0x4000 | (random(0, 0x0FFF))),
		static_cast<uint16_t>(0x8000 | (random(0, 0x3FFF))),
		static_cast<uint32_t>(random(0, 0xFFFFFFFF)),
		static_cast<uint16_t>(random(0, 0xFFFF))
	);

	// Get callback URL from header for debugging
	String callback = server.header("CALLBACK");
	String nt = server.header("NT");

	Serial.printf("DLNA Event subscription: CALLBACK=%s NT=%s\n", callback.c_str(), nt.c_str());

	// Send proper UPnP eventing response
	server.sendHeader("SID", String(sidBuffer));
	server.sendHeader("TIMEOUT", "Second-1800");
	server.sendHeader("Content-Length", "0");
	server.send(200, "text/plain", "");

	// TODO: Store callback URL and send initial event notification
	// For now, just acknowledging the subscription is enough for discovery
}

void handleDlnaStatus() {
  String body = "{\"ok\":true,\"enabled\":";
  body += dlnaReady ? "true" : "false";
  body += ",\"state\":\"" + dlnaTransportState() + "\"";
  body += ",\"uri\":\"" + jsonEscape(dlnaCurrentUri) + "\"";
  body += ",\"volume\":" + String(map(dlnaVolume, 0, 21, 0, 100));
  body += ",\"eth_connected\":" + String(ethHasIp ? "true" : "false");
  body += ",\"wifi_connected\":" + String(wifiHasIp ? "true" : "false");
  body += ",\"active_ip\":\"" + activeNetworkIp().toString() + "\"";
  body += ",\"ssdp_listening\":" + String(ssdpListening ? "true" : "false");
  body += ",\"ssdp_listening\":" + String(ssdpListening ? "true" : "false");
  body += ",\"uuid\":\"" + dlnaUuid + "\"";
  body += ",\"name\":\"" + jsonEscape(dlnaFriendlyName) + "\"";
  body += "}";
  server.send(200, "application/json", body);
}

void handleDlnaName() {
	// No name param -> return current name (status query)
	if (!server.hasArg("name")) {
		String body = "{\"ok\":true,\"name\":\"" + jsonEscape(dlnaFriendlyName) + "\"}";
		server.send(200, "application/json", body);
		return;
	}

	String name = server.arg("name");
	name.trim();
	if (name.length() == 0 || name.length() > 64) {
		sendJson(false, "name required (1-64 chars)");
		return;
	}

	dlnaFriendlyName = name;
	prefs.putString("dlna-name", dlnaFriendlyName);

	// Re-announce under the new name
	if (dlnaReady) {
		sendSsdpByebye();
		delay(100);
		sendSsdpAlive();
	}

	sendJson(true, "DLNA name updated");
}

void handleDlnaIcon() {
	// Minimal 1x1 transparent PNG (43 bytes)
	static const uint8_t png[] PROGMEM = {
		0x89, 0x50, 0x4E, 0x47, 0x0D, 0x0A, 0x1A, 0x0A, 0x00, 0x00, 0x00, 0x0D,
		0x49, 0x48, 0x44, 0x52, 0x00, 0x00, 0x00, 0x01, 0x00, 0x00, 0x00, 0x01,
		0x08, 0x06, 0x00, 0x00, 0x00, 0x1F, 0x15, 0xC4, 0x89, 0x00, 0x00, 0x00,
		0x0A, 0x49, 0x44, 0x41, 0x54, 0x78, 0x9C, 0x63, 0x00, 0x01, 0x00, 0x00,
		0x05, 0x00, 0x01, 0x0D, 0x0A, 0x2D, 0xB4, 0x00, 0x00, 0x00, 0x00, 0x49,
		0x45, 0x4E, 0x44, 0xAE, 0x42, 0x60, 0x82
	};
	server.send_P(200, "image/png", reinterpret_cast<const char*>(png), sizeof(png));
}

void sendSsdpNotify(const String& notifyType) {
  const IPAddress ip = activeNetworkIp();
  if (ip == IPAddress(0, 0, 0, 0)) {
	return;
  }

  const String location = dlnaBaseUrl() + "/dlna/desc.xml";
  String notify = "NOTIFY * HTTP/1.1\r\n";
  notify += "HOST: 239.255.255.250:1900\r\n";
  notify += "CACHE-CONTROL: max-age=" + String(SSDP_NOTIFY_MAX_AGE_SEC) + "\r\n";
  notify += "LOCATION: " + location + "\r\n";
  notify += "NT: " + notifyType + "\r\n";
  notify += "NTS: ssdp:alive\r\n";
  notify += "SERVER: ESP32/Arduino UPnP/1.0 DLNARenderer/1.0\r\n";
  notify += "BOOTID.UPNP.ORG: 1\r\n";
  notify += "CONFIGID.UPNP.ORG: 1\r\n";
  notify += "USN: " + dlnaUdn();
  if (!notifyType.startsWith("uuid:")) {
	notify += "::" + notifyType;
  }
  notify += "\r\n\r\n";

  ssdpNotifyUdp.beginPacket(DLNA_SSDP_MULTICAST_IP, DLNA_SSDP_PORT);
  ssdpNotifyUdp.write(reinterpret_cast<const uint8_t*>(notify.c_str()), notify.length());
  ssdpNotifyUdp.endPacket();
}

void sendSsdpAlive() {
  // Send each announcement twice with small delay for reliability (per UPnP spec)
  for (int repeat = 0; repeat < 2; repeat++) {
	sendSsdpNotify("upnp:rootdevice");
	delay(10);
	sendSsdpNotify(dlnaUdn());
	delay(10);
	sendSsdpNotify(DLNA_DEVICE_TYPE);
	delay(10);
	sendSsdpNotify(DLNA_AVT_SERVICE);
	delay(10);
	sendSsdpNotify(DLNA_RC_SERVICE);
	if (repeat == 0) delay(50);
  }
}

void sendSsdpByebye() {
  const IPAddress ip = activeNetworkIp();
  if (ip == IPAddress(0, 0, 0, 0)) {
	return;
  }

  const String types[] = {"upnp:rootdevice", dlnaUdn(), String(DLNA_DEVICE_TYPE), String(DLNA_AVT_SERVICE), String(DLNA_RC_SERVICE)};
  for (const auto& type : types) {
	String notify = "NOTIFY * HTTP/1.1\r\n";
	notify += "HOST: 239.255.255.250:1900\r\n";
	notify += "NT: " + type + "\r\n";
	notify += "NTS: ssdp:byebye\r\n";
	notify += "USN: " + dlnaUdn();
	if (!type.startsWith("uuid:")) {
	  notify += "::" + type;
	}
	notify += "\r\n\r\n";

	ssdpNotifyUdp.beginPacket(DLNA_SSDP_MULTICAST_IP, DLNA_SSDP_PORT);
	ssdpNotifyUdp.write(reinterpret_cast<const uint8_t*>(notify.c_str()), notify.length());
	ssdpNotifyUdp.endPacket();
  }
}

void sendSsdpResponse(const IPAddress& remoteIp, uint16_t remotePort, const String& searchTarget) {
  const String location = dlnaBaseUrl() + "/dlna/desc.xml";
  String response = "HTTP/1.1 200 OK\r\n";
  response += "CACHE-CONTROL: max-age=" + String(SSDP_NOTIFY_MAX_AGE_SEC) + "\r\n";
  response += "EXT:\r\n";
  response += "LOCATION: " + location + "\r\n";
  response += "SERVER: ESP32/Arduino UPnP/1.0 DLNARenderer/1.0\r\n";
  response += "ST: " + searchTarget + "\r\n";
  response += "BOOTID.UPNP.ORG: 1\r\n";
  response += "CONFIGID.UPNP.ORG: 1\r\n";
  response += "USN: " + dlnaUdn();
  if (!searchTarget.startsWith("uuid:")) {
	response += "::" + searchTarget;
  }
  response += "\r\n\r\n";

  // Send response twice for reliability (per UPnP spec recommendation)
  bool sent = false;
  for (int i = 0; i < 2; i++) {
	ssdpUdp.beginPacket(remoteIp, remotePort);
	const size_t written = ssdpUdp.write(reinterpret_cast<const uint8_t*>(response.c_str()), response.length());
	sent = (ssdpUdp.endPacket() == 1);
	if (!sent) {
	  Serial.printf("  ERROR: Failed to send SSDP response (attempt %d, wrote %d bytes)\n", i + 1, written);
	}
	if (i == 0) delay(5);
  }

  if (sent) {
	Serial.printf("  Sent SSDP response for %s (%d bytes)\n", searchTarget.c_str(), response.length());
	  Serial.printf("    To: %s:%d\n", remoteIp.toString().c_str(), remotePort);
	  Serial.printf("    LOCATION: %s\n", location.c_str());
	  Serial.printf("    Response preview: %s\n", response.substring(0, min(150, (int)response.length())).c_str());
	} else {
	  Serial.printf("  ERROR: All SSDP response attempts failed for %s\n", searchTarget.c_str());
	}
}

void handleSsdpSearch(const String& packet, const IPAddress& remoteIp, uint16_t remotePort) {
  // Packet is already lowercased by caller
  if (packet.indexOf("m-search") < 0 || packet.indexOf("ssdp:discover") < 0) {
	return;
  }

  Serial.printf("SSDP M-SEARCH from %s:%d\n", remoteIp.toString().c_str(), remotePort);

  int stPos = packet.indexOf("\nst:");
  if (stPos < 0) {
	stPos = packet.indexOf("\r\nst:");
  }

  String st = "ssdp:all";
  if (stPos >= 0) {
	int valueStart = packet.indexOf(':', stPos);
	int valueEnd = packet.indexOf('\n', valueStart + 1);
	if (valueStart > 0 && valueEnd > valueStart) {
	  st = packet.substring(valueStart + 1, valueEnd);
	  st.trim();
	}
  }

  Serial.printf("  Search target: '%s'\n", st.c_str());
  Serial.printf("  Full packet:\n%s\n", packet.c_str());

  // Log all M-SEARCH requests for debugging
  static uint32_t msearchCount = 0;
  msearchCount++;
  Serial.printf("  [M-SEARCH #%u]\n", msearchCount);

  // Check if this is from Music Assistant (192.168.2.11)
  const bool isFromMA = (remoteIp[0] == 192 && remoteIp[1] == 168 && remoteIp[2] == 2 && remoteIp[3] == 11);
  Serial.printf("  From Music Assistant: %s\n", isFromMA ? "YES" : "NO");

  String udnLower = dlnaUdn();
  udnLower.toLowerCase();
  String deviceTypeLower = String(DLNA_DEVICE_TYPE);
  deviceTypeLower.toLowerCase();
  String avtServiceLower = String(DLNA_AVT_SERVICE);
  avtServiceLower.toLowerCase();
  String rcServiceLower = String(DLNA_RC_SERVICE);
  rcServiceLower.toLowerCase();

  if (st == "ssdp:all") {
	sendSsdpResponse(remoteIp, remotePort, "upnp:rootdevice");
	sendSsdpResponse(remoteIp, remotePort, DLNA_DEVICE_TYPE);
	sendSsdpResponse(remoteIp, remotePort, DLNA_AVT_SERVICE);
	sendSsdpResponse(remoteIp, remotePort, DLNA_RC_SERVICE);
	sendSsdpResponse(remoteIp, remotePort, dlnaUdn());
	return;
  }

	if (st == "upnp:rootdevice") {
	sendSsdpResponse(remoteIp, remotePort, "upnp:rootdevice");
	return;
  }

  if (st == deviceTypeLower) {
	sendSsdpResponse(remoteIp, remotePort, DLNA_DEVICE_TYPE);
	return;
  }

  if (st == avtServiceLower) {
	sendSsdpResponse(remoteIp, remotePort, DLNA_AVT_SERVICE);
	return;
  }

  if (st == rcServiceLower) {
	sendSsdpResponse(remoteIp, remotePort, DLNA_RC_SERVICE);
	return;
  }

  if (st == udnLower) {
	sendSsdpResponse(remoteIp, remotePort, dlnaUdn());
	return;
  }

  // Fallback: respond to any M-SEARCH we don't recognize (helps debug)
  Serial.printf("  -> Unknown search target, sending generic response\n");
  sendSsdpResponse(remoteIp, remotePort, DLNA_DEVICE_TYPE);
}
#endif

void setupRoutes() {
  server.on("/", HTTP_GET, handleRoot);
	server.on("/names", HTTP_GET, handleNamesPage);
	server.on("/ethernet", HTTP_GET, handleEthernetPage);
	server.on("/rs232", HTTP_GET, handleRs232Page);
  server.on("/api/status", HTTP_GET, handleApiStatus);
	server.on("/api/names", HTTP_GET, handleApiNames);
	server.on("/api/network/ethernet", HTTP_ANY, handleApiEthernetSettings);
	server.on("/api/network/wifi/clear", HTTP_ANY, handleApiWifiClear);
	server.on("/api/name/zone", HTTP_GET, handleApiZoneNameByIndex);
  server.on("/api/name/source", HTTP_GET, handleApiSourceNameByIndex);
  server.on("/api/names/zone", HTTP_ANY, handleApiSetZoneName);
  server.on("/api/names/source", HTTP_ANY, handleApiSetSourceName);
	server.on("/api/names/zone/sources", HTTP_ANY, handleApiSetZoneSourceMask);
  server.on("/api/cmd/power", HTTP_ANY, handleCmdPower);
  server.on("/api/cmd/mute", HTTP_ANY, handleCmdMute);
  server.on("/api/cmd/dnd", HTTP_ANY, handleCmdDnd);
  server.on("/api/cmd/input", HTTP_ANY, handleCmdInput);
  server.on("/api/cmd/volume", HTTP_ANY, handleCmdVolume);
  server.on("/api/cmd/treble", HTTP_ANY, handleCmdTreble);
  server.on("/api/cmd/bass", HTTP_ANY, handleCmdBass);
  server.on("/api/cmd/balance", HTTP_ANY, handleCmdBalance);
  server.on("/api/cmd/query", HTTP_ANY, handleCmdQuery);
	server.on("/api/rs232/state", HTTP_ANY, handleApiRs232State);
  server.on("/api/rs232/send", HTTP_ANY, handleApiRs232Send);
  server.on("/api/rs232/log", HTTP_GET, handleApiRs232Log);
  server.on("/api/rs232/log/clear", HTTP_ANY, handleApiRs232LogClear);
#if MATRIX_ENABLE_DLNA_RENDERER
  server.on("/dlna/desc.xml", HTTP_GET, handleDlnaDescription);
  server.on("/dlna/test.xml", HTTP_GET, []() {
    Serial.println("DLNA: Test endpoint hit!");
    String body = "<?xml version=\"1.0\"?><test><ok>true</ok><timestamp>" + String(millis()) + "</timestamp></test>";
    server.send(200, "text/xml", body);
    Serial.println("DLNA: Test response sent");
  });
  server.on("/dlna/control/avtransport", HTTP_POST, handleDlnaAvTransportControl);
  server.on("/dlna/control/rendering", HTTP_POST, handleDlnaRenderingControl);
  server.on("/dlna/control/connection", HTTP_POST, handleDlnaConnectionControl);
	server.on("/dlna/scpd/avtransport.xml", HTTP_GET, handleDlnaScpdAvTransport);
  server.on("/dlna/scpd/rendering.xml", HTTP_GET, handleDlnaScpdRendering);
  server.on("/dlna/scpd/connection.xml", HTTP_GET, handleDlnaScpdConnection);
  server.on("/dlna/event/avtransport", HTTP_ANY, handleDlnaEventSub);
  server.on("/dlna/event/rendering", HTTP_ANY, handleDlnaEventSub);
  server.on("/dlna/event/connection", HTTP_ANY, handleDlnaEventSub);
  server.on("/dlna/icon.png", HTTP_GET, handleDlnaIcon);
  server.on("/api/dlna/status", HTTP_GET, handleDlnaStatus);
  server.on("/api/dlna/name", HTTP_ANY, handleDlnaName);
  server.on("/api/dlna/test", HTTP_GET, []() {
    String body = "{\"ok\":true,\"uuid\":\"" + dlnaUuid + "\",\"name\":\"" + jsonEscape(dlnaFriendlyName) + "\"";
    body += ",\"ip\":\"" + activeNetworkIp().toString() + "\"";
    body += ",\"ssdp_listening\":" + String(ssdpListening ? "true" : "false");
    body += ",\"eth\":" + String(ethHasIp ? "true" : "false");
    body += ",\"wifi\":" + String(wifiHasIp ? "true" : "false");
    body += ",\"ssdp_port\":" + String(DLNA_SSDP_PORT);
    body += ",\"ssdp_ip\":\"" + DLNA_SSDP_MULTICAST_IP.toString() + "\"";
    body += "}";
    server.send(200, "application/json", body);
  });
  server.on("/api/dlna/announce", HTTP_GET, []() {
    if (dlnaReady) {
      sendSsdpAlive();
      server.send(200, "application/json", "{\"ok\":true,\"message\":\"SSDP announcements sent\"}");
    } else {
      server.send(400, "application/json", "{\"ok\":false,\"message\":\"DLNA not ready\"}");
    }
  });
  server.on("/api/dlna/simulate-ma", HTTP_GET, []() {
    // Simulate what Music Assistant does
    String body = "{\"ok\":true,\"steps\":[";

    // Step 1: Send SSDP response
    body += "\"Sending SSDP response to 192.168.2.11:1900\"";
    sendSsdpResponse(IPAddress(192,168,2,11), 1900, DLNA_DEVICE_TYPE);

    // Step 2: Wait a bit
    delay(100);
    body += ",\"Sent response, waiting for MA to fetch description...\"";

    body += "]}";
    server.send(200, "application/json", body);
  });
  server.on("/api/dlna/force-discover", HTTP_GET, []() {
    // Force a full SSDP announcement burst
    String body = "{\"ok\":true,\"message\":\"Sending SSDP burst\"";

    if (dlnaReady) {
      sendSsdpAlive();
      delay(50);
      sendSsdpAlive();
      delay(50);
      sendSsdpAlive();
      body += ",\"bursts_sent\":3";
    } else {
      body += ",\"error\":\"DLNA not ready\"";
    }

    body += "}";
    server.send(200, "application/json", body);
  });
  server.on("/api/dlna/fetch-desc", HTTP_GET, []() {
    // Simulate what Music Assistant does - fetch the description
    const String url = dlnaBaseUrl() + "/dlna/desc.xml";
    String body = "{\"ok\":true,\"url\":\"" + url + "\"";
    body += ",\"note\":\"Fetch this URL from Music Assistant machine to test\"";
    body += ",\"test_commands\":[";
    body += "\"curl " + url + "\",";
    body += "\"wget -qO- " + url + "\",";
    body += "\"Invoke-WebRequest -Uri " + url + "\"";
    body += "]}";
    server.send(200, "application/json", body);
  });
  server.on("/api/dlna/self-test", HTTP_GET, []() {
    // Self-test: check network and multicast status
    String body = "{\"ok\":true,";
    body += "\"uuid\":\"" + dlnaUuid + "\",";
    body += "\"name\":\"" + jsonEscape(dlnaFriendlyName) + "\",";
    body += "\"active_ip\":\"" + activeNetworkIp().toString() + "\",";
    body += "\"eth_connected\":" + String(ethHasIp ? "true" : "false") + ",";
    body += "\"wifi_connected\":" + String(wifiHasIp ? "true" : "false") + ",";
    body += "\"ssdp_listening\":" + String(ssdpListening ? "true" : "false") + ",";
    body += "\"dlna_ready\":" + String(dlnaReady ? "true" : "false") + ",";
    body += "\"ssdp_port\":" + String(DLNA_SSDP_PORT) + ",";
    body += "\"ssdp_multicast_ip\":\"" + DLNA_SSDP_MULTICAST_IP.toString() + "\"";
    body += "}";
    server.send(200, "application/json", body);
  });
  server.on("/api/dlna/ping-ma", HTTP_GET, []() {
    // Try to reach Music Assistant web interface
    const String maIp = "192.168.2.11";
    const uint16_t maPort = 8095;

    String body = "{\"ok\":true,\"ma_ip\":\"" + maIp + "\",\"ma_port\":" + String(maPort);

    // Simple TCP connection test
    WiFiClient client;
    if (client.connect(maIp.c_str(), maPort)) {
      body += ",\"ma_reachable\":true";
      client.stop();
    } else {
      body += ",\"ma_reachable\":false";
    }

    // Also test common SSDP ports
    body += ",\"ssdp_ports_tested\":[";
    const uint16_t testPorts[] = {1900, 5000, 5001, 1901};
    const char* testData = "TEST";
    for (uint16_t port : testPorts) {
      WiFiUDP testUdp;
      testUdp.begin(0);
      testUdp.beginPacket(maIp.c_str(), port);
      testUdp.write(reinterpret_cast<const uint8_t*>(testData), strlen(testData));
      const bool sent = testUdp.endPacket();
      body += "{\"port\":" + String(port) + ",\"reachable\":" + String(sent ? "true" : "false") + "}";
      if (port != testPorts[3]) body += ",";
      testUdp.stop();
    }
    body += "]}";
    server.send(200, "application/json", body);
  });
  server.on("/api/dlna/desc-log", HTTP_GET, []() {
    // Return log of description requests (stored in a simple counter for now)
    String body = "{\"ok\":true,\"note\":\"Check Serial Monitor for description request logs\"}";
    server.send(200, "application/json", body);
  });
#endif
  server.onNotFound([]() { server.send(404, "application/json", "{\"ok\":false,\"message\":\"not found\"}"); });
}

#if MATRIX_HAS_WEBSOCKET
void onWsEvent(uint8_t clientNum, WStype_t type, uint8_t *payload, size_t length) {
  (void)payload;
  (void)length;
  if (type == WStype_CONNECTED) {
	IPAddress ip = ws.remoteIP(clientNum);
	Serial.printf("WS client %u connected from %u.%u.%u.%u\n", clientNum, ip[0], ip[1], ip[2], ip[3]);
	for (uint8_t z = 1; z <= MATRIX_MAX_ZONES; ++z) {
	  if (zoneState[z].known) {
		String payloadMsg = "{\"type\":\"zone\",\"data\":" + zoneJson(z) + "}";
		ws.sendTXT(clientNum, payloadMsg);
	  }
	}
  }
}
#endif

void processMatrixResponses() {
  MatrixSerial::ParsedMessage msg;
  while (matrix.poll(msg)) {
	if (msg.type == MatrixSerial::RxType::ZoneStatus) {
	  uint8_t z = msg.zone;
	  if (z >= 1 && z <= MATRIX_MAX_ZONES) {
		zoneState[z].known = true;
		zoneState[z].powerOn = msg.zoneStatus.powerOn;
		zoneState[z].muteOn = msg.zoneStatus.muteOn;
		zoneState[z].dndOn = msg.zoneStatus.dndOn;
		if (!holdActive(zoneHold[z].inputUntilMs)) {
		  zoneState[z].input = msg.zoneStatus.input;
		}
		if (!holdActive(zoneHold[z].volumeUntilMs)) {
		  zoneState[z].volumeDb = msg.zoneStatus.volumeDb;
		}
		if (!holdActive(zoneHold[z].trebleUntilMs)) {
		  zoneState[z].trebleDb = msg.zoneStatus.trebleDb;
		}
		if (!holdActive(zoneHold[z].bassUntilMs)) {
		  zoneState[z].bassDb = msg.zoneStatus.bassDb;
		}
		zoneState[z].balanceDb = msg.zoneStatus.balanceDb;
		broadcastZone(z);
	  }
	} else if (msg.type == MatrixSerial::RxType::ErrorStatus) {
	  broadcastInfo("Matrix error code: " + String(msg.errorCode));
	} else if (msg.type == MatrixSerial::RxType::Mp3FileName || msg.type == MatrixSerial::RxType::Mp3ArtistName) {
	  broadcastInfo(String(msg.text));
	}
  }
}

void onNetworkEvent(WiFiEvent_t event) {
  if (event == ARDUINO_EVENT_ETH_GOT_IP) {
	ethHasIp = true;
	Serial.print("Ethernet IP: ");
	Serial.println(ETH.localIP());
	return;
  }
  if (event == ARDUINO_EVENT_ETH_DISCONNECTED || event == ARDUINO_EVENT_ETH_STOP) {
	ethHasIp = false;
	return;
  }
  if (event == ARDUINO_EVENT_WIFI_STA_GOT_IP) {
	wifiHasIp = true;
	Serial.print("WiFi IP: ");
	Serial.println(WiFi.localIP());
	return;
  }
  if (event == ARDUINO_EVENT_WIFI_STA_DISCONNECTED) {
	wifiHasIp = false;
	return;
  }
}

bool connectEthernet(uint32_t timeoutMs) {
  Serial.println("Attempting Ethernet connection...");

  if (!ethStarted) {
	SPI.begin(ETH_SPI_SCK_PIN, ETH_SPI_MISO_PIN, ETH_SPI_MOSI_PIN, ETH_SPI_CS_PIN);
	ethStarted = ETH.begin(ETH_PHY_W5500, ETH_PHY_ADDR, ETH_SPI_CS_PIN, ETH_SPI_IRQ_PIN, ETH_SPI_RST_PIN, SPI);
	if (!ethStarted) {
	  Serial.println("Ethernet init failed");
	  return false;
	}
  }

  if (!ethernetConfig.dhcp) {
	if (!ETH.config(ethernetConfig.ip, ethernetConfig.gateway, ethernetConfig.subnet, ethernetConfig.dns1, ethernetConfig.dns2)) {
	  Serial.println("Ethernet static config failed");
	}
  }

  const uint32_t startMs = millis();
  while (!ethHasIp && (millis() - startMs) < timeoutMs) {
	delay(100);
  }

  if (!ethHasIp) {
	Serial.println("Ethernet did not acquire IP");
	return false;
  }

  Serial.print("Ethernet connected. IP: ");
  Serial.println(ETH.localIP());
  return true;
}

bool connectWifi(uint32_t timeoutMs) {
  WiFi.mode(WIFI_STA);
	WiFi.begin();
  Serial.print("Connecting to WiFi");

  const uint32_t startMs = millis();
  while (WiFi.status() != WL_CONNECTED && (millis() - startMs) < timeoutMs) {
	delay(500);
	Serial.print('.');
  }
  Serial.println();

  if (WiFi.status() != WL_CONNECTED) {
	Serial.println("WiFi connection failed");
	return false;
  }

  wifiHasIp = true;
  Serial.print("WiFi connected. IP: ");
  Serial.println(WiFi.localIP());
  return true;
}

bool hasSavedWifiCredentials() {
	WiFi.mode(WIFI_STA);
  const String ssid = WiFi.SSID();
  return ssid.length() > 0;
}

bool startWifiProvisioningPortal(uint32_t timeoutSec) {
  WiFiManager wm;
  wm.setConfigPortalTimeout(timeoutSec);
  Serial.println("Starting WiFiManager captive portal...");

  if (!wm.autoConnect(WIFI_PORTAL_SSID)) {
	Serial.println("WiFiManager portal timed out or failed");
	return false;
  }

  wifiHasIp = (WiFi.status() == WL_CONNECTED);
  if (wifiHasIp) {
	Serial.print("WiFi provisioned. IP: ");
	Serial.println(WiFi.localIP());
  }
  return wifiHasIp;
}

void connectNetwork() {
  if (connectEthernet(12000)) {
	return;
  }

  if (hasSavedWifiCredentials()) {
	if (connectWifi(15000)) {
	  return;
	}
  }

  startWifiProvisioningPortal(180);
}

#if MATRIX_ENABLE_DLNA_RENDERER
void initDlnaRenderer() {
  const uint64_t chipId = ESP.getEfuseMac();
  char uuidBuffer[37] = {0};
  snprintf(
	uuidBuffer,
	sizeof(uuidBuffer),
	"%08X-0000-1000-8000-%012llX",
	static_cast<uint32_t>(chipId & 0xFFFFFFFFULL),
	static_cast<unsigned long long>(chipId)
  );
  dlnaUuid = uuidBuffer;

  // Default friendly name includes last 4 hex digits of MAC so multiple
  // devices are distinguishable (e.g. "ZoneBridge Streamer-A1B2").
  char macSuffix[5] = {0};
  snprintf(macSuffix, sizeof(macSuffix), "%04X", static_cast<uint16_t>(chipId & 0xFFFFULL));
  const String defaultName = String(DLNA_DEFAULT_NAME_PREFIX) + "-" + macSuffix;
   
  // A custom name saved via /api/dlna/name overrides the default.
  dlnaFriendlyName = prefs.getString("dlna-name", defaultName);
  dlnaFriendlyName.trim();
  if (dlnaFriendlyName.length() == 0) {
	dlnaFriendlyName = defaultName;
  }
  Serial.printf("DLNA friendly name: %s\n", dlnaFriendlyName.c_str());

  Audio::audio_info_callback = [](Audio::msg_t m) {
    Serial.printf("audio_info: %s%s%s\n", m.s ? m.s : "", (m.s && m.msg) ? " " : "", m.msg ? m.msg : "");
  };
  audio.setPinout(PCM5102_I2S_BCLK_PIN, PCM5102_I2S_LRCK_PIN, PCM5102_I2S_DIN_PIN);
  audio.setVolume(dlnaVolume);

  // Initialize SSDP listener - use multicast for both WiFi and Ethernet
  dlnaReady = (activeNetworkIp() != IPAddress(0, 0, 0, 0));

  // For W5500 Ethernet, beginMulticast doesn't work reliably.
  // Instead, we'll use a regular UDP socket bound to port 1900.
  // The W5500 will receive multicast packets if the switch forwards them,
  // but we need to ensure the W5500 accepts multicast frames.

  if (ethHasIp) {
	// Enable multicast reception on W5500 hardware
	w5500EnableSsdpMulticast(DLNA_SSDP_MULTICAST_IP, ETH.localIP());

	// lwIP only delivers multicast datagrams for groups joined via IGMP,
	// so the group must be joined on the Ethernet interface as well.
	ssdpListening = ssdpUdp.beginMulticast(DLNA_SSDP_MULTICAST_IP, DLNA_SSDP_PORT);
	if (!ssdpListening) {
	  ssdpListening = ssdpUdp.begin(DLNA_SSDP_PORT);
	}
	Serial.println("SSDP: Using Ethernet (W5500) - joined multicast group");
  } else if (wifiHasIp) {
	// WiFi supports beginMulticast on ESP32
	ssdpListening = ssdpUdp.beginMulticast(DLNA_SSDP_MULTICAST_IP, DLNA_SSDP_PORT);
	Serial.println("SSDP: Using WiFi multicast");
  } else {
	Serial.println("SSDP: No network interface available");
  }

  if (!ssdpListening) {
	Serial.println("DLNA SSDP listener start failed");
  }

  // Initialize the notify UDP socket (for sending multicast announcements)
  ssdpNotifyUdp.begin(0);  // Use ephemeral port for sending

  Serial.printf("DLNA renderer %s (%s)\n", dlnaReady ? "ready" : "idle", dlnaUdn().c_str());

  if (dlnaReady) {
	// Send initial announcements with small delays between them
	sendSsdpAlive();
	lastSsdpNotifyMs = millis();
	Serial.println("SSDP initial announcements sent");
  }
}

void loopDlnaRenderer() {
  audio.loop();

  if (!ssdpListening) {
	return;
  }

  const uint32_t now = millis();

  // Regular announcement
  if (dlnaReady && (now - lastSsdpNotifyMs >= SSDP_NOTIFY_INTERVAL_MS)) {
	lastSsdpNotifyMs = now;
	sendSsdpAlive();
  }

  // Periodic burst for increased discovery reliability
  if (dlnaReady && (now - lastSsdpBurstMs >= SSDP_BURST_INTERVAL_MS)) {
	lastSsdpBurstMs = now;
	Serial.println("SSDP: Sending announcement burst");
	for (uint8_t i = 0; i < SSDP_BURST_COUNT; i++) {
	  sendSsdpAlive();
	  delay(100);
	}
  }

  const int packetSize = ssdpUdp.parsePacket();
  if (packetSize <= 0) {
	return;
  }

  Serial.printf("SSDP: Received %d bytes from %s:%d\n", packetSize, ssdpUdp.remoteIP().toString().c_str(), ssdpUdp.remotePort());

  String packet;
  packet.reserve(packetSize + 1);
  while (ssdpUdp.available() > 0) {
	packet += static_cast<char>(ssdpUdp.read());
  }

  // Debug: show first 100 chars of packet
  String preview = packet.substring(0, min(100, (int)packet.length()));
  Serial.printf("SSDP: Packet preview: %s\n", preview.c_str());

  String lowered = packet;
  lowered.toLowerCase();
  handleSsdpSearch(lowered, ssdpUdp.remoteIP(), ssdpUdp.remotePort());
}
#endif

void setupOta() {
  ArduinoOTA.setHostname(OTA_HOSTNAME);

  ArduinoOTA.onStart([]() {
	const char* type = (ArduinoOTA.getCommand() == U_FLASH) ? "sketch" : "filesystem";
	Serial.printf("OTA start (%s)\n", type);
  });

  ArduinoOTA.onProgress([](unsigned int progress, unsigned int total) {
	const unsigned int percent = (total == 0U) ? 0U : (progress * 100U) / total;
	Serial.printf("OTA progress: %u%%\r", percent);
  });

  ArduinoOTA.onEnd([]() {
	Serial.println("\nOTA complete");
  });

  ArduinoOTA.onError([](ota_error_t error) {
	Serial.printf("OTA error [%u]\n", static_cast<unsigned int>(error));
  });

  ArduinoOTA.begin();
  Serial.printf("OTA ready. Hostname: %s.local\n", OTA_HOSTNAME);
}

void setup() {
  Serial.begin(115200);
  delay(250);

  WiFi.onEvent(onNetworkEvent);

  // Enable verbose HTTP logging for DLNA debugging
  Serial.println("HTTP Server: Verbose logging enabled for DLNA endpoints");

  MatrixUart.begin(MATRIX_BAUD, SERIAL_8N1, MATRIX_UART_RX_PIN, MATRIX_UART_TX_PIN);
  matrix.setEchoMode(true);

  loadNamesFromPrefs();

	connectNetwork();

	// Wait for network to be fully ready (Ethernet IP assignment is async)
	uint32_t networkWaitStart = millis();
	while (!ethHasIp && !wifiHasIp && (millis() - networkWaitStart < 5000)) {
		delay(100);
	}

#if MATRIX_ENABLE_DLNA_RENDERER
  initDlnaRenderer();
#endif

	const char* headerKeys[] = {"SOAPACTION", "CALLBACK", "NT"};
	server.collectHeaders(headerKeys, 3);
	setupOta();
  setupRoutes();
  server.begin();
  Serial.println("HTTP server started on port 80");

#if MATRIX_HAS_WEBSOCKET
  ws.begin();
  ws.onEvent(onWsEvent);
  Serial.println("WebSocket server started on port 81");
#else
  Serial.println("WebSockets disabled: install arduinoWebSockets to enable live push");
#endif

  matrix.queryAllZoneStatus();
}

void loop() {
	ArduinoOTA.handle();
	server.handleClient();
#if MATRIX_ENABLE_DLNA_RENDERER
  loopDlnaRenderer();
#endif
#if MATRIX_HAS_WEBSOCKET
  ws.loop();
#endif

  if (rs232Paused) {
	capturePausedRs232Rx();
	return;
  }

  processMatrixResponses();

  static uint32_t lastSync = 0;
  const uint32_t now = millis();
	if (now - lastSync > 30000) {
	lastSync = now;
	matrix.queryAllZoneStatus();
  }
}
