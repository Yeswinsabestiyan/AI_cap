
#include <OV7670.h>
#include <WiFi.h>
#include "BMP.h"

// ==========================================
// ESP32 + OV7670 PIN CONFIGURATION
// Keep the same wiring you currently use.
// ==========================================

const int SIOD  = 21;
const int SIOC  = 22;
const int VSYNC = 23;
const int HREF  = 19;
const int PCLK  = 18;
const int XCLK  = 4;

const int D0 = 34;
const int D1 = 35;
const int D2 = 32;
const int D3 = 33;
const int D4 = 25;
const int D5 = 26;
const int D6 = 27;
const int D7 = 14;

// ==========================================
// WIFI
// ==========================================

const char* ssid = "Yeswin ";
const char* password = "yeswin.24";

// ==========================================
// CAMERA AND SERVER
// ==========================================

OV7670* camera = nullptr;
WiFiServer server(80);

unsigned char bmpHeader[BMP::headerSize];

bool cameraReady = false;

// ==========================================
// SEND CAMERA IMAGE
// ==========================================

void sendCameraImage(WiFiClient& client) {

  if (!cameraReady || camera == nullptr) {
    client.println("HTTP/1.1 503 Service Unavailable");
    client.println("Connection: close");
    client.println();
    return;
  }

  // Capture one frame
  camera->oneFrame();

  size_t imageSize = camera->xres * camera->yres * 2;
  size_t totalSize = BMP::headerSize + imageSize;

  client.println("HTTP/1.1 200 OK");
  client.println("Content-Type: image/bmp");
  client.println("Cache-Control: no-store");
  client.println("Connection: close");
  client.println("Content-Length: " + String(totalSize));
  client.println();

  // Send BMP header
  client.write(bmpHeader, BMP::headerSize);

  // Send camera frame
  const uint8_t* frame =
      (const uint8_t*)camera->frame;

  size_t sent = 0;

  while (sent < imageSize && client.connected()) {

    size_t remaining = imageSize - sent;
    size_t chunk = remaining > 1024 ? 1024 : remaining;

    size_t written = client.write(frame + sent, chunk);

    if (written == 0) {
      break;
    }

    sent += written;
  }
}

// ==========================================
// WEB PAGE
// ==========================================

void sendWebPage(WiFiClient& client) {

  client.println("HTTP/1.1 200 OK");
  client.println("Content-Type: text/html");
  client.println("Connection: close");
  client.println();

  client.print(R"rawliteral(
<!DOCTYPE html>
<html>
<head>
<meta name="viewport" content="width=device-width, initial-scale=1">
<title>AI Cap Camera</title>

<style>
body {
  font-family: Arial;
  text-align: center;
  background: #eeeeee;
  margin: 20px;
}

h2 {
  color: #222;
}

img {
  width: 100%;
  max-width: 480px;
  border: 2px solid black;
  background: white;
}

button {
  padding: 12px 20px;
  margin: 10px;
  font-size: 16px;
}

#status {
  margin: 12px;
  color: green;
}
</style>
</head>

<body>

<h2>AI Cap - Camera Preview</h2>

<div id="status">Connecting to camera...</div>

<img id="camera" alt="Camera feed">

<br>

<button onclick="startCamera()">Start Camera</button>
<button onclick="stopCamera()">Stop Camera</button>

<script>

let running = false;
let refreshTimer = null;

function refreshFrame() {

  if (!running) return;

  const img = document.getElementById("camera");

  img.src = "/camera?t=" + Date.now();

  img.onload = function() {
    document.getElementById("status").innerText =
      "Camera running";
  };

  img.onerror = function() {
    document.getElementById("status").innerText =
      "Waiting for camera...";
  };

  refreshTimer = setTimeout(refreshFrame, 500);
}

function startCamera() {

  if (running) return;

  running = true;

  document.getElementById("status").innerText =
    "Starting camera...";

  refreshFrame();
}

function stopCamera() {

  running = false;

  clearTimeout(refreshTimer);

  document.getElementById("camera").src = "";

  document.getElementById("status").innerText =
    "Camera stopped";
}

startCamera();

</script>

</body>
</html>
)rawliteral");
}

// ==========================================
// HANDLE HTTP REQUEST
// ==========================================

void handleClient() {

  WiFiClient client = server.available();

  if (!client) return;

  client.setTimeout(2000);

  unsigned long start = millis();

  while (!client.available() &&
         millis() - start < 2000) {
    delay(5);
  }

  if (!client.available()) {
    client.stop();
    return;
  }

  String request = client.readStringUntil('\n');
  request.trim();

  // Discard remaining HTTP headers
  while (client.connected()) {

    String line = client.readStringUntil('\n');

    if (line == "\r" || line.length() == 0) {
      break;
    }

    if (millis() - start > 3000) {
      break;
    }
  }

  if (request.startsWith("GET /camera")) {

    Serial.println("Capturing frame...");
    sendCameraImage(client);

  } else {

    sendWebPage(client);

  }

  delay(2);
  client.stop();
}

// ==========================================
// SETUP
// ==========================================

void setup() {

  Serial.begin(115200);
  delay(1000);

  Serial.println();
  Serial.println("==============================");
  Serial.println("AI CAP - OV7670 CAMERA");
  Serial.println("==============================");

  // Initialize camera
  Serial.println("Initializing camera...");

  camera = new OV7670(
    OV7670::Mode::QQVGA_RGB565,
    SIOD,
    SIOC,
    VSYNC,
    HREF,
    XCLK,
    PCLK,
    D0,
    D1,
    D2,
    D3,
    D4,
    D5,
    D6,
    D7
  );

  if (camera == nullptr) {

    Serial.println("Camera allocation failed!");
    return;

  }

  BMP::construct16BitHeader(
    bmpHeader,
    camera->xres,
    camera->yres
  );

  cameraReady = true;

  Serial.printf(
    "Camera ready: %d x %d\n",
    camera->xres,
    camera->yres
  );

  // Connect Wi-Fi
  Serial.println("Connecting to Wi-Fi...");

  WiFi.mode(WIFI_STA);
  WiFi.begin(ssid, password);

  int attempts = 0;

  while (WiFi.status() != WL_CONNECTED &&
         attempts < 40) {

    delay(500);
    Serial.print(".");

    attempts++;

  }

  Serial.println();

  if (WiFi.status() != WL_CONNECTED) {

    Serial.println("Wi-Fi connection failed!");
    return;

  }

  Serial.println("Wi-Fi connected!");

  Serial.print("IP address: ");
  Serial.println(WiFi.localIP());

  // Start server
  server.begin();

  Serial.println("Web server started!");

  Serial.print("Open: http://");
  Serial.println(WiFi.localIP());

}

// ==========================================
// MAIN LOOP
// ==========================================

void loop() {

  if (WiFi.status() != WL_CONNECTED) {
    delay(100);
    return;
  }

  handleClient();

}
