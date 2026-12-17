#include <OV7670.h>
#include <WiFi.h>

const char* ssid = "Yeswin ";
const char* password = "yeswin.24";

// Confirmed wiring - DO NOT CHANGE
const int SIOD = 21;
const int SIOC = 22;
const int VSYNC = 34;
const int HREF = 35;
const int XCLK = 32;
const int PCLK = 33;
const int D0 = 27;
const int D1 = 19;
const int D2 = 18;
const int D3 = 15;
const int D4 = 14;
const int D5 = 13;
const int D6 = 12;
const int D7 = 4;

OV7670* camera = nullptr;
WiFiServer server(80);

static uint8_t camPid = 0;
static uint8_t camVer = 0;
static uint8_t camCom9 = 0;
static uint8_t camCom11 = 0;
static uint8_t camClkrc = 0;

// Write a single OV7670 SCCB/I2C register (7-bit address 0x21; Wire initialized by OV7670::i2c)
static void writeCamReg(uint8_t reg, uint8_t val) {
  Wire.beginTransmission(0x21);
  Wire.write(reg);
  Wire.write(val);
  Wire.endTransmission(true);
}

// Read a single OV7670 SCCB/I2C register (SCCB requires STOP before read)
static bool readCamReg(uint8_t reg, uint8_t* val) {
  Wire.beginTransmission(0x21);
  Wire.write(reg);
  if (Wire.endTransmission(true) != 0) return false;
  if (Wire.requestFrom((uint8_t)0x21, (uint8_t)1) != 1) return false;
  *val = Wire.read();
  return true;
}

// Apply tuned ISP settings for cleaner color, gamma, and lower noise in QQVGA RGB565
static void configureCameraQuality() {
  // Verify SCCB communication via OV7670 PID (0x0A -> 0x76) and VER (0x0B -> 0x73)
  readCamReg(0x0A, &camPid);
  readCamReg(0x0B, &camVer);

  // Ensure night mode is OFF (COM11 bit 7 = 0; auto 50/60Hz + exposure timing)
  writeCamReg(0x3B, 0x0A); // COM11

  // Enable gamma + UV saturation auto-adjust
  writeCamReg(0x3D, 0xC0); // COM13

  // Standard OV7670 gamma curve (lifts shadows, prevents harsh highlight clipping)
  writeCamReg(0x7A, 0x20); // SLOP
  writeCamReg(0x7B, 0x10); // GAM1
  writeCamReg(0x7C, 0x1E); // GAM2
  writeCamReg(0x7D, 0x35); // GAM3
  writeCamReg(0x7E, 0x5A); // GAM4
  writeCamReg(0x7F, 0x69); // GAM5
  writeCamReg(0x80, 0x76); // GAM6
  writeCamReg(0x81, 0x80); // GAM7
  writeCamReg(0x82, 0x88); // GAM8
  writeCamReg(0x83, 0x8F); // GAM9
  writeCamReg(0x84, 0x96); // GAM10
  writeCamReg(0x85, 0xA3); // GAM11
  writeCamReg(0x86, 0xAF); // GAM12
  writeCamReg(0x87, 0xC4); // GAM13
  writeCamReg(0x88, 0xD7); // GAM14
  writeCamReg(0x89, 0xE8); // GAM15

  // Balanced color matrix (~1.2x saturation for natural, non-washed-out colors)
  writeCamReg(0x4F, 0x99); // MTX1
  writeCamReg(0x50, 0x99); // MTX2
  writeCamReg(0x51, 0x00); // MTX3
  writeCamReg(0x52, 0x2A); // MTX4
  writeCamReg(0x53, 0x72); // MTX5
  writeCamReg(0x54, 0x99); // MTX6
  writeCamReg(0x58, 0x9E); // MTXS

  // Tone, exposure, and gain ceiling: COM9=0x18 caps AGC at 4x (vs 0x38 = 16x)
  writeCamReg(0x55, 0x00); // BRIGHT: neutral
  writeCamReg(0x56, 0x44); // CONTRAS: slight contrast boost
  writeCamReg(0x14, 0x18); // COM9: 4x max AGC gain ceiling
  writeCamReg(0x24, 0x78); // AEW: AE upper limit
  writeCamReg(0x25, 0x68); // AEB: AE lower limit
  writeCamReg(0x26, 0xD4); // VPT: AE fast mode region

  // Hardware de-noise, bad-pixel correction, AWB gain, and gentle edge enhancement
  writeCamReg(0x76, 0xE1); // REG76: black/white pixel correction
  writeCamReg(0x41, 0x38); // COM16: AWB gain + de-noise + edge auto-adjust
  writeCamReg(0x3F, 0x04); // EDGE: gentle hardware edge enhancement
  writeCamReg(0x4C, 0x06); // DNSTH: light de-noise threshold

  // Read back key registers to confirm writes succeeded
  readCamReg(0x14, &camCom9);
  readCamReg(0x3B, &camCom11);
  readCamReg(0x11, &camClkrc);
}

static int parseQueryInt(const String& req, const char* key, int defVal) {
  int idx = req.indexOf(key);
  if (idx < 0) return defVal;
  idx += strlen(key);
  int val = req.substring(idx).toInt();
  return val > 0 ? val : defVal;
}

void setup() {
  Serial.begin(115200);
  delay(1000);
  Serial.println("\nStarting AI Cap...");

  camera = new OV7670(
    OV7670::Mode::QQVGA_RGB565,
    SIOD, SIOC, VSYNC, HREF, XCLK, PCLK,
    D0, D1, D2, D3, D4, D5, D6, D7
  );

  if (camera == nullptr || camera->frame == nullptr) {
    Serial.println("Camera initialization failed!");
    return;
  }
  configureCameraQuality();
  Serial.printf("OV7670 PID=0x%02X VER=0x%02X COM9=0x%02X COM11=0x%02X CLKRC=0x%02X\n",
                camPid, camVer, camCom9, camCom11, camClkrc);
  Serial.printf("Free heap: %u bytes | Max alloc: %u bytes\n",
                ESP.getFreeHeap(), ESP.getMaxAllocHeap());

  WiFi.mode(WIFI_STA);
  WiFi.setSleep(false);
  WiFi.setTxPower(WIFI_POWER_19_5dBm);
  WiFi.begin(ssid, password);
  Serial.print("Connecting to WiFi");

  unsigned long st = millis();
  while (WiFi.status() != WL_CONNECTED && millis() - st < 20000) {
    delay(500);
    Serial.print(".");
  }
  if (WiFi.status() != WL_CONNECTED) {
    Serial.println("\nWiFi connection failed!");
    return;
  }

  WiFi.setSleep(false);

  Serial.println("\nWiFi connected!");
  Serial.print("IP address: ");
  Serial.println(WiFi.localIP());
  Serial.print("RSSI: ");
  Serial.println(WiFi.RSSI());

  server.begin();
  server.setNoDelay(true);
  Serial.println("Ready: /raw and /status");
}

void loop() {
  if (WiFi.status() != WL_CONNECTED) {
    static unsigned long lastReconnect = 0;
    if (millis() - lastReconnect > 5000) {
      lastReconnect = millis();
      Serial.println("WiFi disconnected, reconnecting...");
      WiFi.reconnect();
    }
    delay(50);
    return;
  }

  WiFiClient client = server.available();
  if (!client) return;

  unsigned long t0 = millis();
  while (!client.available() && client.connected() && millis() - t0 < 3000) {
    delay(1);
  }
  if (!client.available()) {
    client.stop();
    return;
  }

  String request = client.readStringUntil('\n');
  request.trim();
  while (client.connected()) {
    String line = client.readStringUntil('\n');
    if (line == "\r" || line.length() == 0) break;
  }

  if (request.indexOf("GET /status") >= 0) {
    char json[256];
    snprintf(json, sizeof(json),
             "{\"xres\":%d,\"yres\":%d,\"rssi\":%d,\"freeHeap\":%u,\"maxAlloc\":%u,"
             "\"pid\":\"0x%02X\",\"com9\":\"0x%02X\",\"com11\":\"0x%02X\",\"clkrc\":\"0x%02X\"}",
             camera->xres, camera->yres, WiFi.RSSI(),
             ESP.getFreeHeap(), ESP.getMaxAllocHeap(),
             camPid, camCom9, camCom11, camClkrc);
    client.println("HTTP/1.1 200 OK");
    client.println("Content-Type: application/json");
    client.println("Connection: close");
    client.println();
    client.print(json);
    client.stop();
    return;
  }

  if (request.indexOf("GET /raw") < 0) {
    client.println("HTTP/1.1 404 Not Found");
    client.println("Connection: close");
    client.println();
    client.stop();
    return;
  }

  // Optional A/B test query params: ?chunk=2872&nodelay=1&fmt=rgb565|gray
  size_t chunkSize = (size_t)parseQueryInt(request, "chunk=", 2872);
  if (chunkSize < 512) chunkSize = 512;
  if (chunkSize > 8192) chunkSize = 8192;

  bool noDelay = (request.indexOf("nodelay=0") < 0);
  bool sendGray = (request.indexOf("fmt=gray") >= 0);

  client.setNoDelay(noDelay);
  client.setTimeout(5);

  const size_t pixels = (size_t)camera->xres * camera->yres;
  const size_t frameSize = sendGray ? pixels : (pixels * 2);
  uint8_t* grayBuf = sendGray ? (uint8_t*)malloc(pixels) : nullptr;
  if (sendGray && grayBuf == nullptr) {
    sendGray = false; // Fallback to RGB565 if allocation fails
  }

  client.println("HTTP/1.1 200 OK");
  client.println("Content-Type: application/octet-stream");
  client.println("Cache-Control: no-cache");
  client.println("Connection: close");
  client.println();

  Serial.printf("Stream started | fmt=%s | chunk=%u | nodelay=%d\n",
                sendGray ? "gray" : "rgb565", (unsigned)chunkSize, noDelay ? 1 : 0);

  unsigned long capMs = 0, sendMs = 0, frames = 0, dropped = 0;
  unsigned long lastPrint = millis();

  while (client.connected()) {
    unsigned long c0 = millis();
    camera->oneFrame();
    capMs += millis() - c0;

    const uint8_t* txPtr = (const uint8_t*)camera->frame;
    if (sendGray) {
      // Convert little-endian RGB565 [low, high] to 8-bit luma (R+2G+B)>>2
      const uint8_t* src = (const uint8_t*)camera->frame;
      for (size_t i = 0; i < pixels; i++) {
        uint16_t p = (uint16_t)src[2 * i] | ((uint16_t)src[2 * i + 1] << 8);
        uint16_t r = ((p >> 11) & 0x1F) << 3;
        uint16_t g = ((p >> 5) & 0x3F) << 2;
        uint16_t b = (p & 0x1F) << 3;
        grayBuf[i] = (uint8_t)((r + (g << 1) + b) >> 2);
      }
      txPtr = grayBuf;
    }

    unsigned long s0 = millis();
    size_t total = 0;
    unsigned long zeroSince = 0;

    while (total < frameSize && client.connected()) {
      size_t chunk = frameSize - total;
      if (chunk > chunkSize) chunk = chunkSize;
      size_t n = client.write(txPtr + total, chunk);
      if (n == 0) {
        if (zeroSince == 0) zeroSince = millis();
        if (millis() - zeroSince > 500) {
          dropped++;
          break;
        }
        delay(1);
        continue;
      }
      zeroSince = 0;
      total += n;
    }
    sendMs += millis() - s0;

    if (total != frameSize) break;
    frames++;

    if (millis() - lastPrint >= 2000) {
      unsigned long dt = millis() - lastPrint;
      Serial.printf("FPS: %.2f | cap: %lu ms | send: %lu ms | total: %lu ms | RSSI: %d | heap: %u\n",
                    frames * 1000.0 / dt,
                    frames ? capMs / frames : 0,
                    frames ? sendMs / frames : 0,
                    frames ? dt / frames : 0,
                    WiFi.RSSI(),
                    ESP.getFreeHeap());
      frames = 0;
      capMs = 0;
      sendMs = 0;
      lastPrint = millis();
    }
  }

  if (grayBuf) free(grayBuf);
  client.stop();
  Serial.printf("Stream stopped (incomplete: %lu)\n", dropped);
}
