#include <OV7670.h>
#include <WiFi.h>
#include <Wire.h>

// ===================== COMPILE-TIME EXPERIMENT FLAGS =====================
#define ENABLE_ISP_TUNING   1               // 1 = apply OV7670 ISP tuning, 0 = library defaults only
#define SEND_MODE           0               // 0 = RGB565 (38400 B), 1 = RGB332 (19200 B), 2 = GRAY8 (19200 B)
#define TCP_CHUNK_SIZE      2872            // Test: 1436, 2872, 5744
#define TCP_NODELAY_ENABLED true            // Test: true, false
#define PIPELINE_SEND       0               // Overlapping capture with WiFi caused scrambled pixels earlier, so default is 0 (clean frames).
#define WIFI_TX_POWER       WIFI_POWER_15dBm // Default 15 dBm (19.5 dBm can brown out on battery)

// Sensor clock stepping constants (OV7670 library enables 8 MHz XCLK)
#define CAM_XCLK_HZ         8000000         // Library default 8 MHz
#define CAM_CLKRC           0x80            // 0x11: 0x80 = direct ext clock, 0x81 = /2, 0x00 = PLL/1
#define CAM_DBLV            0x0A            // 0x6B: 0x0A = PLL bypass, 0x4A = 4x PLL
// =======================================================================

const char* ssid = "Yeswin ";
const char* password = "yeswin.24";

// Confirmed wiring - DO NOT CHANGE (3.3V only)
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

// Write a single OV7670 SCCB/I2C register (7-bit address 0x21; Wire initialized by OV7670::i2c)
static bool writeCamReg(uint8_t reg, uint8_t val) {
  Wire.beginTransmission(0x21);
  Wire.write(reg);
  Wire.write(val);
  return Wire.endTransmission(true) == 0;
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

static bool verifyCameraI2C() {
  uint8_t pid = 0, ver = 0;
  bool okPid = readCamReg(0x0A, &pid);
  bool okVer = readCamReg(0x0B, &ver);
  if (!okPid || !okVer) {
    Serial.println("ERROR: OV7670 SCCB/I2C readback failed! Check SIOD(21)/SIOC(22) and XCLK.");
    return false;
  }
  Serial.printf("OV7670 ID readback: PID=0x%02X (expect 0x76), VER=0x%02X (expect 0x73)\n", pid, ver);
  if (pid != 0x76 || ver != 0x73) {
    Serial.println("ERROR: Unexpected OV7670 PID/VER! Register writes may not be reaching sensor.");
    return false;
  }
  return true;
}

static void configureCameraQuality() {
  // Task 3: Clock & Night Mode (night mode OFF so FPS does not drop in dim light)
  writeCamReg(0x11, CAM_CLKRC); // CLKRC
  writeCamReg(0x6B, CAM_DBLV);  // DBLV (PLL control)
  writeCamReg(0x3B, 0x0A);      // COM11: night mode OFF (bit 7 = 0), auto 50/60Hz

#if ENABLE_ISP_TUNING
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

  // Task 2: COM9 = 0x18 caps AGC gain at 4x (0x38 was 16x)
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
#endif

  uint8_t com9 = 0, com11 = 0, clkrc = 0;
  readCamReg(0x14, &com9);
  readCamReg(0x3B, &com11);
  readCamReg(0x11, &clkrc);
  Serial.printf("Verified regs: COM9=0x%02X COM11=0x%02X CLKRC=0x%02X\n", com9, com11, clkrc);
}

static void convertFrameToTxBuffer(const uint8_t* src, uint8_t* dst, size_t pixels) {
#if SEND_MODE == 0
  memcpy(dst, src, pixels * 2);
#elif SEND_MODE == 1
  // RGB565 (little-endian [low, high]) -> RGB332 (R[7:5] G[7:5] B[7:6])
  for (size_t i = 0; i < pixels; i++) {
    uint16_t p = (uint16_t)src[2 * i] | ((uint16_t)src[2 * i + 1] << 8);
    uint8_t r3 = (p >> 13) & 0x07;
    uint8_t g3 = (p >> 8) & 0x07;
    uint8_t b2 = (p >> 3) & 0x03;
    dst[i] = (uint8_t)((r3 << 5) | (g3 << 2) | b2);
  }
#elif SEND_MODE == 2
  // RGB565 (little-endian [low, high]) -> GRAY8 ((R + 2*G + B) >> 2)
  for (size_t i = 0; i < pixels; i++) {
    uint16_t p = (uint16_t)src[2 * i] | ((uint16_t)src[2 * i + 1] << 8);
    uint16_t r = ((p >> 11) & 0x1F) << 3;
    uint16_t g = ((p >> 5) & 0x3F) << 2;
    uint16_t b = (p & 0x1F) << 3;
    dst[i] = (uint8_t)((r + (g << 1) + b) >> 2);
  }
#endif
}

static bool sendAll(WiFiClient& client, const uint8_t* buf, size_t len) {
  size_t total = 0;
  unsigned long zeroSince = 0;
  while (total < len && client.connected()) {
    size_t chunk = len - total;
    if (chunk > TCP_CHUNK_SIZE) chunk = TCP_CHUNK_SIZE;
    size_t n = client.write(buf + total, chunk);
    if (n == 0) {
      if (zeroSince == 0) zeroSince = millis();
      if (millis() - zeroSince > 500) return false;
      delay(1);
      continue;
    }
    zeroSince = 0;
    total += n;
  }
  return total == len;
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

  // Ensure Wire is active on SIOD/SIOC (OV7670::i2c already calls Wire.begin(SIOD, SIOC))
  verifyCameraI2C();
  configureCameraQuality();

  // Task 9: Report max contiguous heap and whether 320x240 (153,600 B) fits
  uint32_t maxAlloc = ESP.getMaxAllocHeap();
  Serial.printf("Free heap: %u B | MaxAllocHeap: %u B | QVGA (153600 B) fits: %s\n",
                ESP.getFreeHeap(), maxAlloc, (maxAlloc >= 153600) ? "YES" : "NO (OV7670.cpp also lacks QVGA setup)");

  WiFi.mode(WIFI_STA);
  WiFi.setSleep(false);
  WiFi.setTxPower(WIFI_TX_POWER);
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
  Serial.printf("\nWiFi connected! IP: %s | RSSI: %d\n",
                WiFi.localIP().toString().c_str(), WiFi.RSSI());

  server.begin();
  server.setNoDelay(TCP_NODELAY_ENABLED);
  Serial.println("Ready: /raw");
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

  client.setNoDelay(TCP_NODELAY_ENABLED);
  client.setTimeout(5);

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

  if (request.indexOf("GET /raw") < 0) {
    client.println("HTTP/1.1 404 Not Found");
    client.println("Connection: close");
    client.println();
    client.stop();
    return;
  }

  const size_t pixels = (size_t)camera->xres * camera->yres;
#if SEND_MODE == 0
  const char* modeName = "RGB565";
  const size_t frameSize = pixels * 2;
#elif SEND_MODE == 1
  const char* modeName = "RGB332";
  const size_t frameSize = pixels;
#elif SEND_MODE == 2
  const char* modeName = "GRAY8";
  const size_t frameSize = pixels;
#endif

  uint8_t* txBuffer = (uint8_t*)malloc(frameSize);
  if (txBuffer == nullptr) {
    Serial.println("ERROR: Failed to allocate txBuffer!");
    client.println("HTTP/1.1 500 Internal Server Error");
    client.println("Connection: close");
    client.println();
    client.stop();
    return;
  }

  client.println("HTTP/1.1 200 OK");
  client.println("Content-Type: application/octet-stream");
  client.println("Cache-Control: no-cache");
  client.printf("X-Mode: %s\r\n", modeName);
  client.printf("X-Frame-Bytes: %u\r\n", (unsigned)frameSize);
  client.println("Connection: close");
  client.println();

  Serial.printf("Stream started | Mode=%s | Bytes=%u | Chunk=%u | NoDelay=%d | Pipeline=%d\n",
                modeName, (unsigned)frameSize, (unsigned)TCP_CHUNK_SIZE,
                TCP_NODELAY_ENABLED ? 1 : 0, PIPELINE_SEND);

#if PIPELINE_SEND
  struct TxCtx {
    WiFiClient* client;
    uint8_t* buf;
    size_t len;
    SemaphoreHandle_t readySem;
    SemaphoreHandle_t doneSem;
    volatile bool stop;
    volatile bool ok;
    volatile unsigned long sendMs;
  };

  TxCtx ctx = {
    &client, txBuffer, frameSize,
    xSemaphoreCreateBinary(), xSemaphoreCreateBinary(),
    false, true, 0
  };
  xSemaphoreGive(ctx.doneSem);

  auto txTaskFn = [](void* arg) {
    TxCtx* c = (TxCtx*)arg;
    while (true) {
      xSemaphoreTake(c->readySem, portMAX_DELAY);
      if (c->stop) break;
      unsigned long s0 = millis();
      c->ok = sendAll(*(c->client), c->buf, c->len);
      c->sendMs = millis() - s0;
      xSemaphoreGive(c->doneSem);
    }
    vTaskDelete(nullptr);
  };

  TaskHandle_t txTask = nullptr;
  xTaskCreatePinnedToCore(txTaskFn, "wifi_tx", 4096, &ctx, 1, &txTask, 0);

  unsigned long capMs = 0, copyMs = 0, sendMsSum = 0, frames = 0, lastPrint = millis();
  while (client.connected()) {
    unsigned long c0 = millis();
    camera->oneFrame();
    capMs += millis() - c0;

    xSemaphoreTake(ctx.doneSem, portMAX_DELAY);
    if (!ctx.ok) break;
    sendMsSum += ctx.sendMs;

    unsigned long m0 = millis();
    convertFrameToTxBuffer((const uint8_t*)camera->frame, txBuffer, pixels);
    copyMs += millis() - m0;

    xSemaphoreGive(ctx.readySem);
    frames++;

    if (millis() - lastPrint >= 2000) {
      unsigned long dt = millis() - lastPrint;
      Serial.printf("FPS: %.2f | capture: %lu ms | copy: %lu ms | send: %lu ms | total: %lu ms | RSSI: %d\n",
                    frames * 1000.0 / dt,
                    frames ? capMs / frames : 0,
                    frames ? copyMs / frames : 0,
                    frames ? sendMsSum / frames : 0,
                    frames ? dt / frames : 0,
                    WiFi.RSSI());
      frames = 0; capMs = 0; copyMs = 0; sendMsSum = 0; lastPrint = millis();
    }
  }

  xSemaphoreTake(ctx.doneSem, pdMS_TO_TICKS(1000));
  ctx.stop = true;
  xSemaphoreGive(ctx.readySem);
  delay(20);
  vSemaphoreDelete(ctx.readySem);
  vSemaphoreDelete(ctx.doneSem);
#else
  unsigned long capMs = 0, copyMs = 0, sendMs = 0, frames = 0, lastPrint = millis();
  while (client.connected()) {
    unsigned long c0 = millis();
    camera->oneFrame();
    capMs += millis() - c0;

    unsigned long m0 = millis();
    convertFrameToTxBuffer((const uint8_t*)camera->frame, txBuffer, pixels);
    copyMs += millis() - m0;

    unsigned long s0 = millis();
    bool ok = sendAll(client, txBuffer, frameSize);
    sendMs += millis() - s0;

    if (!ok) break;
    frames++;

    if (millis() - lastPrint >= 2000) {
      unsigned long dt = millis() - lastPrint;
      Serial.printf("FPS: %.2f | capture: %lu ms | copy: %lu ms | send: %lu ms | total: %lu ms | RSSI: %d\n",
                    frames * 1000.0 / dt,
                    frames ? capMs / frames : 0,
                    frames ? copyMs / frames : 0,
                    frames ? sendMs / frames : 0,
                    frames ? dt / frames : 0,
                    WiFi.RSSI());
      frames = 0; capMs = 0; copyMs = 0; sendMs = 0; lastPrint = millis();
    }
  }
#endif

  free(txBuffer);
  client.stop();
  Serial.println("Stream stopped");
}
