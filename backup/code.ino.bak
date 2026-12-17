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

// Write a single OV7670 SCCB/I2C register (7-bit address 0x21)
static void writeCamReg(uint8_t reg, uint8_t val) {
  Wire.beginTransmission(0x21);
  Wire.write(reg);
  Wire.write(val);
  Wire.endTransmission();
}

// Apply tuned ISP settings for cleaner color, gamma, and lower noise in QQVGA RGB565
static void configureCameraQuality() {
  // Enable gamma + UV saturation auto-adjust
  writeCamReg(0x3D, 0xC0); // COM13: Gamma enable, UV auto-adjust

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
  writeCamReg(0x58, 0x9E); // MTXS (matrix signs)

  // Tone, exposure, and gain ceiling (reduce high-gain noise & highlight blowout)
  writeCamReg(0x55, 0x00); // BRIGHT: neutral
  writeCamReg(0x56, 0x44); // CONTRAS: slight contrast boost
  writeCamReg(0x14, 0x38); // COM9: cap AGC gain at 4x (reduces noise)
  writeCamReg(0x24, 0x78); // AEW: AE upper limit
  writeCamReg(0x25, 0x68); // AEB: AE lower limit
  writeCamReg(0x26, 0xD4); // VPT: AE fast mode region

  // Hardware de-noise, bad-pixel correction, AWB gain, and gentle edge enhancement
  writeCamReg(0x76, 0xE1); // REG76: black/white pixel correction
  writeCamReg(0x41, 0x38); // COM16: AWB gain + de-noise + edge auto-adjust
  writeCamReg(0x3F, 0x04); // EDGE: gentle hardware edge enhancement
  writeCamReg(0x4C, 0x06); // DNSTH: light de-noise threshold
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
  Serial.println("Camera initialized and ISP tuned!");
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

  client.setNoDelay(true);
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

  const size_t frameSize = (size_t)camera->xres * camera->yres * 2;

  client.println("HTTP/1.1 200 OK");
  client.println("Content-Type: application/octet-stream");
  client.println("Cache-Control: no-cache");
  client.println("Connection: close");
  client.println();

  Serial.println("Stream started");

  uint8_t* txBuffer = (uint8_t*)malloc(frameSize);
  if (txBuffer == nullptr) {
    unsigned long capMs = 0, sendMs = 0, frames = 0, lastPrint = millis();
    while (client.connected()) {
      unsigned long c0 = millis();
      camera->oneFrame();
      capMs += millis() - c0;

      const uint8_t* frame = (const uint8_t*)camera->frame;
      unsigned long s0 = millis();
      size_t total = 0;
      unsigned long zeroSince = 0;
      while (total < frameSize && client.connected()) {
        size_t n = client.write(frame + total, frameSize - total);
        if (n == 0) {
          if (zeroSince == 0) zeroSince = millis();
          if (millis() - zeroSince > 500) break;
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
        Serial.printf("FPS: %.2f | capture: %lu ms | send: %lu ms | RSSI: %d\n",
                      frames * 1000.0 / (millis() - lastPrint),
                      frames ? capMs / frames : 0,
                      frames ? sendMs / frames : 0,
                      WiFi.RSSI());
        frames = 0; capMs = 0; sendMs = 0; lastPrint = millis();
      }
    }
    client.stop();
    Serial.println("Stream stopped");
    return;
  }

  // Pipelined double-buffer: Core 0 sends txBuffer while Core 1 captures next frame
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
      size_t total = 0;
      unsigned long zeroSince = 0;
      while (total < c->len && c->client->connected()) {
        size_t n = c->client->write(c->buf + total, c->len - total);
        if (n == 0) {
          if (zeroSince == 0) zeroSince = millis();
          if (millis() - zeroSince > 500) break;
          vTaskDelay(1);
          continue;
        }
        zeroSince = 0;
        total += n;
      }
      c->sendMs = millis() - s0;
      c->ok = (total == c->len);
      xSemaphoreGive(c->doneSem);
    }
    vTaskDelete(nullptr);
  };

  TaskHandle_t txTask = nullptr;
  xTaskCreatePinnedToCore(txTaskFn, "wifi_tx", 4096, &ctx, 1, &txTask, 0);

  unsigned long capMs = 0, sendMsSum = 0, frames = 0, lastPrint = millis();

  while (client.connected()) {
    unsigned long c0 = millis();
    camera->oneFrame();
    capMs += millis() - c0;

    // Wait for previous Wi-Fi send to finish before swapping into txBuffer
    xSemaphoreTake(ctx.doneSem, portMAX_DELAY);
    if (!ctx.ok) break;
    sendMsSum += ctx.sendMs;

    memcpy(txBuffer, camera->frame, frameSize);
    xSemaphoreGive(ctx.readySem);
    frames++;

    if (millis() - lastPrint >= 2000) {
      Serial.printf("FPS: %.2f | capture: %lu ms | send: %lu ms | RSSI: %d\n",
                    frames * 1000.0 / (millis() - lastPrint),
                    frames ? capMs / frames : 0,
                    frames ? sendMsSum / frames : 0,
                    WiFi.RSSI());
      frames = 0;
      capMs = 0;
      sendMsSum = 0;
      lastPrint = millis();
    }
  }

  xSemaphoreTake(ctx.doneSem, pdMS_TO_TICKS(1000));
  ctx.stop = true;
  xSemaphoreGive(ctx.readySem);
  delay(20);
  vSemaphoreDelete(ctx.readySem);
  vSemaphoreDelete(ctx.doneSem);
  free(txBuffer);

  client.stop();
  Serial.println("Stream stopped");
}
