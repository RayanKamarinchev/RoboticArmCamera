#include "WiFi.h"
#include "esp_camera.h"
#include "esp_timer.h"
#include "img_converters.h"
#include "Arduino.h"
#include "soc/soc.h"           // Disable brownout problems
#include "soc/rtc_cntl_reg.h"  // Disable brownout problems
#include "driver/rtc_io.h"
#include <HTTPClient.h>
#include <FS.h>
#include <SPIFFS.h>
// #include <WiFiClientSecure.h>
#include <WiFiClient.h>
#include <esp_now.h>

const char *ssid = "M-Tel_DF97";
const char *password = "4857544371DF9731";
uint8_t receiverMAC[] = { 0xCC, 0x7B, 0x5C, 0xF1, 0x2F, 0x80 };
String serverName = "192.168.100.13";
int serverPort = 5000;
WiFiClient client;


volatile bool isFirstImage = true;
String failWord = "500";
double currentAngles[6] = { 30, 100, 100, 155, 6, 160 };

const char *requestTypes[] = {
  "/get_position",
  "/get_depth",
  "/debug"
};

enum RequestType {
  POSITION = 0,
  DEPTH = 1,
  DEBUG = 2,
};


enum Command {
  NONE = 0,
  TAKE_PHOTO = 1,
  PHOTO_TAKEN = 2
};

typedef struct {
  uint8_t command;
  double angles[6];
  char serverIp[32];
} struct_message;

struct_message dataToSend;
struct_message receivedData;

#define PWDN_GPIO_NUM 32
#define RESET_GPIO_NUM -1
#define XCLK_GPIO_NUM 0
#define SIOD_GPIO_NUM 26
#define SIOC_GPIO_NUM 27
#define Y9_GPIO_NUM 35
#define Y8_GPIO_NUM 34
#define Y7_GPIO_NUM 39
#define Y6_GPIO_NUM 36
#define Y5_GPIO_NUM 21
#define Y4_GPIO_NUM 19
#define Y3_GPIO_NUM 18
#define Y2_GPIO_NUM 5
#define VSYNC_GPIO_NUM 25
#define HREF_GPIO_NUM 23
#define PCLK_GPIO_NUM 22
#define FLASH_GPIO_NUM 4

void sendMessage(Command command) {
  dataToSend.command = command;

  esp_now_send(receiverMAC, (uint8_t *)&dataToSend, sizeof(dataToSend));
}

void onReceive(const esp_now_recv_info *info, const uint8_t *data, int len) {
  memcpy(&receivedData, data, sizeof(receivedData));

  if (receivedData.command == TAKE_PHOTO) {
    for (int i = 0; i < 6; i++) {
      currentAngles[i] = receivedData.angles[i];
    }

    if(receivedData.serverIp != nullptr && receivedData.serverIp[0] != '\0'){
      serverName = String(receivedData.serverIp);
    }
  }
}

void initESPNow() {
  if (esp_now_init() != ESP_OK) {
    Serial.println("ESP-NOW init failed");
    return;
  }

  esp_now_peer_info_t peerInfo = {};
  memcpy(peerInfo.peer_addr, receiverMAC, 6);
  peerInfo.channel = 0;
  peerInfo.encrypt = false;

  esp_now_add_peer(&peerInfo);
  esp_now_register_recv_cb(onReceive);
}

void flashOnForNSeconds(float seconds) {
  digitalWrite(FLASH_GPIO_NUM, HIGH);
  delay(seconds * 1000);
  digitalWrite(FLASH_GPIO_NUM, LOW);
}

void initCamera() {
  WRITE_PERI_REG(RTC_CNTL_BROWN_OUT_REG, 0);  // Disable brownout detector

  camera_config_t config;
  config.ledc_channel = LEDC_CHANNEL_0;
  config.ledc_timer = LEDC_TIMER_0;
  config.pin_d0 = Y2_GPIO_NUM;
  config.pin_d1 = Y3_GPIO_NUM;
  config.pin_d2 = Y4_GPIO_NUM;
  config.pin_d3 = Y5_GPIO_NUM;
  config.pin_d4 = Y6_GPIO_NUM;
  config.pin_d5 = Y7_GPIO_NUM;
  config.pin_d6 = Y8_GPIO_NUM;
  config.pin_d7 = Y9_GPIO_NUM;
  config.pin_xclk = XCLK_GPIO_NUM;
  config.pin_pclk = PCLK_GPIO_NUM;
  config.pin_vsync = VSYNC_GPIO_NUM;
  config.pin_href = HREF_GPIO_NUM;
  config.pin_sscb_sda = SIOD_GPIO_NUM;
  config.pin_sscb_scl = SIOC_GPIO_NUM;
  config.pin_pwdn = PWDN_GPIO_NUM;
  config.pin_reset = RESET_GPIO_NUM;
  config.xclk_freq_hz = 20000000;
  config.pixel_format = PIXFORMAT_JPEG;

  config.frame_size = FRAMESIZE_UXGA;
  // config.frame_size = FRAMESIZE_VGA;
  config.jpeg_quality = 4;  //lower number is better quality
  config.fb_count = 2;

  esp_err_t err = esp_camera_init(&config);
  if (err != ESP_OK) {
    Serial.printf("Camera init failed with error 0x%x", err);
    ESP.restart();
  }

  sensor_t * s = esp_camera_sensor_get();
  s->set_exposure_ctrl(s, 1);
  s->set_gain_ctrl(s, 1);
  s->set_aec2(s, 0);                  // simpler exposure mode
  s->set_aec_value(s, 120);           // exposure target for bright scenes
  s->set_gainceiling(s, GAINCEILING_4X); // limits maximum gain
}

void initAndConnectWifi() {
  WiFi.begin(ssid, password);
  WiFi.mode(WIFI_STA);
  Serial.print("Connecting to WiFi");
  while (WiFi.status() != WL_CONNECTED) {
    delay(500);
    Serial.print(".");
  }
  Serial.println("");
  Serial.print("Connected! IP address: ");
  Serial.println(WiFi.localIP());

  Serial.println("Connecting to server: " + serverName);

  if (client.connect(serverName.c_str(), serverPort)) {
    Serial.println("Connection to " + serverName + " successful.");
    return;
  }
  Serial.println("Connection to " + serverName + " failed.");
}

void waitCameraControl() {
  delay(200);
  for (int i = 0; i < 3; i++) {
    camera_fb_t *fb = esp_camera_fb_get();
    if (!fb) {
      Serial.println("Camera capture failed");
      flashOnForNSeconds(0.2);
      delay(200);
      flashOnForNSeconds(0.2);
      i--;
      continue;
    }
    esp_camera_fb_return(fb);
    Serial.println("Image discarded");
  }
}

bool sendPhotoToServer(String serverPath) {
  // digitalWrite(FLASH_GPIO_NUM, HIGH);
  // delay(200);
  camera_fb_t *fb = esp_camera_fb_get();
  // digitalWrite(FLASH_GPIO_NUM, LOW);
  if (!fb) {
    Serial.println("Camera capture failed");
    flashOnForNSeconds(0.2);
    delay(200);
    flashOnForNSeconds(0.2);
    
    return false;
  }

  Serial.println("Connecting to server: " + serverName);

  if (!client.connect(serverName.c_str(), serverPort)) {
    Serial.println("Connection to " + serverName + " failed.");
    esp_camera_fb_return(fb);
    delay(1000);
    return false;
  }

  Serial.println("Connection successful!");

  String boundary = "superUnique3879boundary";

  String head =
    "--" + boundary + "\r\n"
                      "Content-Disposition: form-data; name=\"imageFile\"; filename=\"image_"
    + String(isFirstImage ? 1 : 2) + ".jpg\"\r\n"
                                     "Content-Type: image/jpeg\r\n\r\n";

  String debugPart = "";
  if (serverPath == requestTypes[DEBUG]) {
    String anglesStr = "";
    for (int i = 0; i < 6; i++) {
      anglesStr += String(currentAngles[i], 2);
      if (i < 5) {
        anglesStr += "_";
      }
    }

    debugPart =
      "\r\n--" + boundary + "\r\n" + "Content-Disposition: form-data; name=\"angles\"\r\n\r\n" + anglesStr + "\r\n";
  }

  String tail = "--" + boundary + "--\r\n";

  uint32_t totalLen = head.length() + fb->len + debugPart.length() + tail.length();

  client.println("POST " + serverPath + " HTTP/1.1");
  client.println("Host: " + serverName);
  client.println("Content-Length: " + String(totalLen + 2));
  client.println("Content-Type: multipart/form-data; boundary=" + boundary);
  client.println();
  client.print(head);

  Serial.println("Sending image...");
  WiFi.setSleep(false);

  size_t chunkSize = 4096;
  uint8_t *buf = fb->buf;

  for (size_t i = 0; i < fb->len; i += chunkSize) {
    size_t sizeToSend = (i + chunkSize < fb->len) ? chunkSize : fb->len - i;
    client.write(buf + i, sizeToSend);
    delay(0);
  }

  client.print("\r\n");

  if (debugPart.length() > 0) {
    client.print(debugPart);
  }

  client.print(tail);

  esp_camera_fb_return(fb);
  Serial.println("Image sent.");

  String response = "";
  uint32_t start = millis();
  while (client.connected() && millis() - start < 1000) {
    while (client.available()) {
      char c = client.read();
      response += c;
    }
  }

  Serial.println("Server responded");

  client.stop();
  isFirstImage = !isFirstImage;

  return response.indexOf(failWord) == -1;
}

void setup() {
  Serial.begin(115200);
  pinMode(FLASH_GPIO_NUM, OUTPUT);

  initAndConnectWifi();

  initCamera();

  waitCameraControl();

  initESPNow();
}

void loop() {
  // if (!photoRequested) return;

  // photoRequested = false;

  // Serial.println("Taking photo");

  // flashOnForNSeconds(1);

  // if (sendPhotoToServer(requestTypes[POSITION])) {
  //   Serial.println("sent");
  //   sendMessage(PHOTO_TAKEN);
  // } else {
  //   photoRequested = true;
  // }
  if (receivedData.command == TAKE_PHOTO) {
      // flashOnForNSeconds(1);

      if (sendPhotoToServer(requestTypes[POSITION])) {
          Serial.println("sent to arm");
          for (int i = 0; i < 10; i++) {
            sendMessage(PHOTO_TAKEN);
            delay(100);
          }
          receivedData.command = NONE;
      }
    }
}