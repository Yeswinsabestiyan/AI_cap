#include <OV7670.h>
#include <WiFi.h>
#include <WiFiUdp.h>
#include <Wire.h>

// ===================== COMPILE-TIME CONFIGURATION FLAGS =====================
#define PROTO_VERSION       1
#define ENABLE_ISP_TUNING   1               // 1 = apply OV7670 ISP tuning, 0 = library defaults
#define SEND_MODE           0               // 0 = RGB565 (38400 B), 1 = RGB332 (19200 B), 2 = GRAY8 (19200 B)
#define TCP_CHUNK_SIZE      2872            // 2 x 1436 TCP MSS
#define TCP_NODELAY_ENABLED true
#define PIPELINE_SEND       0               // Sequential default: overlapping capture with WiFi caused scrambled pixels earlier
#define WIFI_TX_TASK_STACK  8192            // Safe stack size for wifi_tx task (when PIPELINE_SEND == 1)
#define WIFI_TX_POWER       WIFI_POWER_15dBm

// Sensor clock & timing profiles (0 = conservative default, 1 = PLL 4x test, 2 = COM10 PCLK_HB test)
#define CAM_XCLK_HZ         8000000         // Passed to OV7670 constructor -> ClockEnable(XCLK, CAM_XCLK_HZ)
#define CAM_TIMING_PROFILE  0

// Optional experimental UDP transport (0 = TCP only [default], 1 = also serve UDP port 8888)
#define ENABLE_UDP          0
#define UDP_PORT            8888
#define UDP_CHUNK_PAYLOAD   1000
// ============================================================================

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
bool serverStarted = false;

#if ENABLE_UDP
WiFiUDP udp;
bool udpStarted = false;
IPAddress udpPeerIp;
uint16_t udpPeerPort = 0;
unsigned long udpLastHelloMs = 0;
#endif

// Runtime telemetry for /status
static volatile float lastFps = 0.0f;
static volatile unsigned long lastCapMs = 0;
static volatile unsigned long lastSendMs = 0;
static uint32_t frameCounter = 0;

struct __attribute__((packed)) TcpFrameHeader {
  char magic[4];       // "AICP"
  uint32_t frameId;
  uint8_t protoVer;    // PROTO_VERSION
  uint8_t mode;        // SEND_MODE (0=RGB565, 1=RGB332, 2=GRAY8)
  uint16_t payloadLen; // frameSize in bytes
};

#if ENABLE_UDP
struct __attribute__((packed)) UdpChunkHeader {
  char magic[4];       // "AICU"
  uint32_t frameId;
  uint16_t chunkIdx;
  uint8_t totalChunks;
  uint8_t mode;
  uint16_t chunkBytes;
};
#endif

static bool writeCamReg(uint8_t reg, uint8_t val) {
  Wire.beginTransmission(0x21);
  Wire.write(reg);
  Wire.write(val);
  return Wire.endTransmission(true) == 0;
}

static bool readCamReg(uint8_t reg, uint8_t* val) {
  Wire.beginTransmission(0x21);
  Wire.write(reg);
  if (Wire.endTransmission(true) != 0) return false;
  if (Wire.requestFrom((uint8_t)0x21, (uint8_t)1) != 1) return false;
  *val = Wire.read();
  return true;
}

// Safe read-modify-write helper: preserves unrelated register bits and verifies write
static bool modifyCamReg(uint8_t reg, uint8_t mask, uint8_t val, const char* name) {
  uint8_t cur = 0;
  if (!readCamReg(reg, &cur)) {
    Serial.printf("ERROR: readCamReg(0x%02X %s) failed\n", reg, name);
    return false;
  }
  uint8_t next = (cur & ~mask) | (val & mask);
  if (!writeCamReg(reg, next)) {
    Serial.printf("ERROR: writeCamReg(0x%02X %s, 0x%02X) failed\n", reg, name, next);
    return false;
  }
  uint8_t verify = 0;
  if (!readCamReg(reg, &verify) || (verify & mask) != (val & mask)) {
    Serial.printf("ERROR: verify(0x%02X %s) wrote 0x%02X, read 0x%02X\n", reg, name, next, verify);
    return false;
  }
  return true;
}

static bool verifyCameraI2C() {
  uint8_t pid = 0, ver = 0;
  if (!readCamReg(0x0A, &pid) || !readCamReg(0x0B, &ver)) {
    Serial.println("ERROR: OV7670 SCCB/I2C readback failed! Check SIOD(21)/SIOC(22) and XCLK.");
    return false;
  }
  Serial.printf("OV7670 ID readback: PID=0x%02X (expect 0x76), VER=0x%02X (expect 0x73)\n", pid, ver);
  if (pid != 0x76 || ver != 0x73) {
    Serial.println("ERROR: Unexpected OV7670 PID/VER!");
    return false;
  }
  return true;
}

static void configureCameraQuality() {
  // Always ensure night mode is OFF (COM11 bit 7 = 0) while preserving 50/60Hz & exposure bits
  modifyCamReg(0x3B, 0x80, 0x00, "COM11_NIGHT_OFF");

  // Timing profile (conservative default = 0)
#if CAM_TIMING_PROFILE == 0
  // Preserve library CLKRC (0x80) and DBLV (0x0A)
#elif CAM_TIMING_PROFILE == 1
  // Experimental: 4x PLL (DBLV[7:6]=01) with CLKRC=0x00
  modifyCamReg(0x6B, 0xC0, 0x40, "DBLV_PLL4X");
  writeCamReg(0x11, 0x00);
#elif CAM_TIMING_PROFILE == 2
  // Experimental: COM10 bit 5 (PCLK does not toggle during HBLANK)
  modifyCamReg(0x15, 0x20, 0x20, "COM10_PCLK_HB");
#endif

#if ENABLE_ISP_TUNING
  // COM13 (0x3D): enable Gamma (bit 7) + UV auto-saturation (bit 6), preserve bits [5:0] (incl. UV swap bit 0)
  modifyCamReg(0x3D, 0xC0, 0xC0, "COM13");

  // Standard OV7670 16-point gamma curve
  writeCamReg(0x7A, 0x20); writeCamReg(0x7B, 0x10); writeCamReg(0x7C, 0x1E); writeCamReg(0x7D, 0x35);
  writeCamReg(0x7E, 0x5A); writeCamReg(0x7F, 0x69); writeCamReg(0x80, 0x76); writeCamReg(0x81, 0x80);
  writeCamReg(0x82, 0x88); writeCamReg(0x83, 0x8F); writeCamReg(0x84, 0x96); writeCamReg(0x85, 0xA3);
  writeCamReg(0x86, 0xAF); writeCamReg(0x87, 0xC4); writeCamReg(0x88, 0xD7); writeCamReg(0x89, 0xE8);

  // Balanced color matrix (~1.2x saturation)
  writeCamReg(0x4F, 0x99); writeCamReg(0x50, 0x99); writeCamReg(0x51, 0x00);
  writeCamReg(0x52, 0x2A); writeCamReg(0x53, 0x72); writeCamReg(0x54, 0x99);
  writeCamReg(0x58, 0x9E);

  // Brightness, contrast, AE limits, and COM9 bits[6:4]=001 (4x max AGC gain ceiling)
  writeCamReg(0x55, 0x00);
  writeCamReg(0x56, 0x44);
  modifyCamReg(0x14, 0x70, 0x10, "COM9_4X");
  writeCamReg(0x24, 0x78);
  writeCamReg(0x25, 0x68);
  writeCamReg(0x26, 0xD4);

  // Bad-pixel correction, COM16 bits[5:3] (AWB gain + denoise + edge auto), edge, denoise
  writeCamReg(0x76, 0xE1);
  modifyCamReg(0x41, 0x38, 0x38, "COM16");
  writeCamReg(0x3F, 0x04);
  writeCamReg(0x4C, 0x06);
#endif

  uint8_t com9 = 0, com11 = 0, com13 = 0, clkrc = 0, dblv = 0;
  readCamReg(0x14, &com9);
  readCamReg(0x3B, &com11);
  readCamReg(0x3D, &com13);
  readCamReg(0x11, &clkrc);
  readCamReg(0x6B, &dblv);
  Serial.printf("Regs: COM9=0x%02X COM11=0x%02X COM13=0x%02X CLKRC=0x%02X DBLV=0x%02X\n",
                com9, com11, com13, clkrc, dblv);
}

static const char* getModeName() {
#if SEND_MODE == 0
  return "RGB565";
#elif SEND_MODE == 1
  return "RGB332";
#elif SEND_MODE == 2
  return "GRAY8";
#endif
}

static size_t getFrameBytes() {
  size_t pixels = (size_t)camera->xres * camera->yres;
  return (SEND_MODE == 0) ? (pixels * 2) : pixels;
}

static void convertFrameToTxBuffer(const uint8_t* src, uint8_t* dst, size_t pixels) {
#if SEND_MODE == 0
  memcpy(dst, src, pixels * 2);
#elif SEND_MODE == 1
  for (size_t i = 0; i < pixels; i++) {
    uint16_t p = (uint16_t)src[2 * i] | ((uint16_t)src[2 * i + 1] << 8);
    uint8_t r3 = (p >> 13) & 0x07;
    uint8_t g3 = (p >> 8) & 0x07;
    uint8_t b2 = (p >> 3) & 0x03;
    dst[i] = (uint8_t)((r3 << 5) | (g3 << 2) | b2);
  }
#elif SEND_MODE == 2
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

static void ensureWiFiAndServer() {
  if (WiFi.status() != WL_CONNECTED) {
    if (serverStarted) {
      server.stop();
      serverStarted = false;
      Serial.println("WiFi lost; HTTP server stopped.");
    }
#if ENABLE_UDP
    if (udpStarted) {
      udp.stop();
      udpStarted = false;
    }
#endif
    static unsigned long lastAttempt = 0;
    if (millis() - lastAttempt >= 5000) {
      lastAttempt = millis();
      Serial.println("Connecting to WiFi...");
      WiFi.disconnect(false);
      WiFi.begin(ssid, password);
    }
    return;
  }

  if (!serverStarted) {
    WiFi.setSleep(false);
    WiFi.setTxPower(WIFI_TX_POWER);
    server.begin();
    server.setNoDelay(TCP_NODELAY_ENABLED);
    serverStarted = true;
    Serial.printf("WiFi connected! IP: %s | RSSI: %d | Server started (/raw, /status)\n",
                  WiFi.localIP().toString().c_str(), WiFi.RSSI());
#if ENABLE_UDP
    if (!udpStarted && udp.begin(UDP_PORT)) {
      udpStarted = true;
      Serial.printf("UDP listener started on port %d\n", UDP_PORT);
    }
#endif
  }
}

#if ENABLE_UDP
static void handleUdpDiscoveryAndStream() {
  if (!udpStarted) return;
  int pktSize = udp.parsePacket();
  if (pktSize > 0) {
    char msg[32];
    int n = udp.read(msg, sizeof(msg) - 1);
    if (n > 0) {
      msg[n] = '\0';
      if (strncmp(msg, "AICP_HELLO", 10) == 0 || strncmp(msg, "AICP_DISCOVER", 13) == 0) {
        udpPeerIp = udp.remoteIP();
        udpPeerPort = udp.remotePort();
        udpLastHelloMs = millis();
        udp.beginPacket(udpPeerIp, udpPeerPort);
        udp.print("AICP_ACK");
        udp.endPacket();
      }
    }
  }

  if (udpPeerPort == 0 || (millis() - udpLastHelloMs > 5000)) return;

  const size_t pixels = (size_t)camera->xres * camera->yres;
  const size_t frameSize = getFrameBytes();
  uint8_t* txBuf = (uint8_t*)malloc(frameSize);
  if (!txBuf) return;

  unsigned long c0 = millis();
  camera->oneFrame();
  lastCapMs = millis() - c0;

  convertFrameToTxBuffer((const uint8_t*)camera->frame, txBuf, pixels);
  uint32_t fid = ++frameCounter;
  uint8_t totalChunks = (uint8_t)((frameSize + UDP_CHUNK_PAYLOAD - 1) / UDP_CHUNK_PAYLOAD);

  unsigned long s0 = millis();
  for (uint8_t ci = 0; ci < totalChunks; ci++) {
    size_t offset = (size_t)ci * UDP_CHUNK_PAYLOAD;
    size_t cbytes = frameSize - offset;
    if (cbytes > UDP_CHUNK_PAYLOAD) cbytes = UDP_CHUNK_PAYLOAD;

    UdpChunkHeader hdr = {{'A', 'I', 'C', 'U'}, fid, ci, totalChunks, (uint8_t)SEND_MODE, (uint16_t)cbytes};
    udp.beginPacket(udpPeerIp, udpPeerPort);
    udp.write((const uint8_t*)&hdr, sizeof(hdr));
    udp.write(txBuf + offset, cbytes);
    udp.endPacket();
    delay(1); // Controlled pacing for ESP32 Wi-Fi queue
  }
  lastSendMs = millis() - s0;
  free(txBuf);
}
#endif

void setup() {
  Serial.begin(115200);
  delay(1000);
  Serial.println("\nStarting AI Cap...");

  // Task 3: Configure XCLK via OV7670 constructor -> ClockEnable(XCLK, CAM_XCLK_HZ) before VSYNC/regs
  camera = new OV7670(
    OV7670::Mode::QQVGA_RGB565,
    SIOD, SIOC, VSYNC, HREF, XCLK, PCLK,
    D0, D1, D2, D3, D4, D5, D6, D7,
    CAM_XCLK_HZ
  );

  if (camera == nullptr || camera->frame == nullptr) {
    Serial.println("ERROR: Camera initialization failed!");
    return;
  }

  verifyCameraI2C();
  configureCameraQuality();

  uint32_t maxAlloc = ESP.getMaxAllocHeap();
  Serial.printf("Free heap: %u B | MaxAllocHeap: %u B | QVGA (153600 B) fits: %s\n",
                ESP.getFreeHeap(), maxAlloc, (maxAlloc >= 153600) ? "YES" : "NO");

  WiFi.mode(WIFI_STA);
  WiFi.setSleep(false);
  WiFi.setTxPower(WIFI_TX_POWER);
  WiFi.begin(ssid, password);

  // Wait up to 8s initially, then loop() handles connect/reconnect without ever permanently exiting
  unsigned long st = millis();
  while (WiFi.status() != WL_CONNECTED && millis() - st < 8000) {
    delay(250);
    Serial.print(".");
  }
  Serial.println();
  ensureWiFiAndServer();
}

void loop() {
  ensureWiFiAndServer();
  if (!serverStarted) {
    delay(50);
    return;
  }

#if ENABLE_UDP
  handleUdpDiscoveryAndStream();
#endif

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

  if (request.indexOf("GET /status") >= 0) {
    char json[320];
    snprintf(json, sizeof(json),
             "{\"device\":\"AI_CAP\",\"status\":\"ok\",\"proto\":%d,\"ip\":\"%s\","
             "\"xres\":%d,\"yres\":%d,\"mode\":\"%s\",\"frameBytes\":%u,"
             "\"rssi\":%d,\"freeHeap\":%u,\"maxAlloc\":%u,"
             "\"capMs\":%lu,\"sendMs\":%lu,\"fps\":%.2f}",
             PROTO_VERSION, WiFi.localIP().toString().c_str(),
             camera->xres, camera->yres, getModeName(), (unsigned)getFrameBytes(),
             WiFi.RSSI(), ESP.getFreeHeap(), ESP.getMaxAllocHeap(),
             lastCapMs, lastSendMs, lastFps);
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

  const size_t pixels = (size_t)camera->xres * camera->yres;
  const size_t frameSize = getFrameBytes();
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
  client.printf("X-Proto-Version: %d\r\n", PROTO_VERSION);
  client.printf("X-Mode: %s\r\n", getModeName());
  client.printf("X-Frame-Bytes: %u\r\n", (unsigned)frameSize);
  client.printf("X-Width: %d\r\n", camera->xres);
  client.printf("X-Height: %d\r\n", camera->yres);
  client.println("Connection: close");
  client.println();

  Serial.printf("Stream started | Mode=%s | Bytes=%u | Chunk=%u | NoDelay=%d | Pipeline=%d\n",
                getModeName(), (unsigned)frameSize, (unsigned)TCP_CHUNK_SIZE,
                TCP_NODELAY_ENABLED ? 1 : 0, PIPELINE_SEND);

#if PIPELINE_SEND
  struct TxCtx {
    WiFiClient* client;
    uint8_t* buf;
    size_t len;
    TcpFrameHeader hdr;
    SemaphoreHandle_t readySem;
    SemaphoreHandle_t doneSem;
    volatile bool stop;
    volatile bool ok;
    volatile unsigned long sendMs;
    volatile UBaseType_t stackHwm;
  };

  TxCtx ctx = {
    &client, txBuffer, frameSize,
    {{'A', 'I', 'C', 'P'}, 0, PROTO_VERSION, (uint8_t)SEND_MODE, (uint16_t)frameSize},
    xSemaphoreCreateBinary(), xSemaphoreCreateBinary(),
    false, true, 0, 0
  };
  xSemaphoreGive(ctx.doneSem);

  auto txTaskFn = [](void* arg) {
    TxCtx* c = (TxCtx*)arg;
    while (true) {
      xSemaphoreTake(c->readySem, portMAX_DELAY);
      if (c->stop) break;
      unsigned long s0 = millis();
      bool ok = sendAll(*(c->client), (const uint8_t*)&c->hdr, sizeof(c->hdr));
      if (ok) ok = sendAll(*(c->client), c->buf, c->len);
      c->sendMs = millis() - s0;
      c->ok = ok;
      c->stackHwm = uxTaskGetStackHighWaterMark(NULL);
      xSemaphoreGive(c->doneSem);
    }
    vTaskDelete(nullptr);
  };

  TaskHandle_t txTask = nullptr;
  BaseType_t taskOk = xTaskCreatePinnedToCore(
      txTaskFn, "wifi_tx", WIFI_TX_TASK_STACK, &ctx, 1, &txTask, 0);
  if (taskOk != pdPASS) {
    Serial.printf("ERROR: wifi_tx task creation failed (freeHeap=%u, maxAlloc=%u)\n",
                  ESP.getFreeHeap(), ESP.getMaxAllocHeap());
    vSemaphoreDelete(ctx.readySem);
    vSemaphoreDelete(ctx.doneSem);
    free(txBuffer);
    client.stop();
    return;
  }

  unsigned long capMs = 0, copyMs = 0, sendMsSum = 0, frames = 0, lastPrint = millis();
  while (client.connected() && WiFi.status() == WL_CONNECTED) {
    unsigned long c0 = millis();
    camera->oneFrame();
    capMs += millis() - c0;

    xSemaphoreTake(ctx.doneSem, portMAX_DELAY);
    if (!ctx.ok) break;
    sendMsSum += ctx.sendMs;

    unsigned long m0 = millis();
    convertFrameToTxBuffer((const uint8_t*)camera->frame, txBuffer, pixels);
    ctx.hdr.frameId = ++frameCounter;
    copyMs += millis() - m0;

    xSemaphoreGive(ctx.readySem);
    frames++;

    if (millis() - lastPrint >= 2000) {
      unsigned long dt = millis() - lastPrint;
      lastFps = frames * 1000.0f / dt;
      lastCapMs = frames ? capMs / frames : 0;
      lastSendMs = frames ? sendMsSum / frames : 0;
      Serial.printf("FPS: %.2f | capture: %lu ms | copy: %lu ms | send: %lu ms | total: %lu ms | RSSI: %d | stackHWM: %u\n",
                    lastFps, lastCapMs, frames ? copyMs / frames : 0, lastSendMs,
                    frames ? dt / frames : 0, WiFi.RSSI(), (unsigned)ctx.stackHwm);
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
  while (client.connected() && WiFi.status() == WL_CONNECTED) {
    unsigned long c0 = millis();
    camera->oneFrame();
    capMs += millis() - c0;

    unsigned long m0 = millis();
    convertFrameToTxBuffer((const uint8_t*)camera->frame, txBuffer, pixels);
    copyMs += millis() - m0;

    TcpFrameHeader hdr = {{'A', 'I', 'C', 'P'}, ++frameCounter, PROTO_VERSION, (uint8_t)SEND_MODE, (uint16_t)frameSize};
    unsigned long s0 = millis();
    bool ok = sendAll(client, (const uint8_t*)&hdr, sizeof(hdr));
    if (ok) ok = sendAll(client, txBuffer, frameSize);
    sendMs += millis() - s0;

    if (!ok) break;
    frames++;

    if (millis() - lastPrint >= 2000) {
      unsigned long dt = millis() - lastPrint;
      lastFps = frames * 1000.0f / dt;
      lastCapMs = frames ? capMs / frames : 0;
      lastSendMs = frames ? sendMs / frames : 0;
      Serial.printf("FPS: %.2f | capture: %lu ms | copy: %lu ms | send: %lu ms | total: %lu ms | RSSI: %d\n",
                    lastFps, lastCapMs, frames ? copyMs / frames : 0, lastSendMs,
                    frames ? dt / frames : 0, WiFi.RSSI());
      frames = 0; capMs = 0; copyMs = 0; sendMs = 0; lastPrint = millis();
    }
  }
#endif

  free(txBuffer);
  client.stop();
  Serial.println("Stream stopped");
}
