#include "esp_camera.h"
#include <WiFi.h>
#include <WebServer.h>
#include <stdio.h>

// ESP32-S3 N16R8 CAM with the onboard OV2640 camera.
#define PWDN_GPIO_NUM  -1
#define RESET_GPIO_NUM -1
#define XCLK_GPIO_NUM  15
#define SIOD_GPIO_NUM  4
#define SIOC_GPIO_NUM  5
#define Y2_GPIO_NUM    11
#define Y3_GPIO_NUM    9
#define Y4_GPIO_NUM    8
#define Y5_GPIO_NUM    10
#define Y6_GPIO_NUM    12
#define Y7_GPIO_NUM    18
#define Y8_GPIO_NUM    17
#define Y9_GPIO_NUM    16
#define VSYNC_GPIO_NUM 6
#define HREF_GPIO_NUM  7
#define PCLK_GPIO_NUM  13

static const char kApSsid[] = "CamVision-CAM";
static const char kApPassword[] = "CamVision123";
static const char kStreamBoundary[] = "camvisionframe";

static const uint8_t kPacketMagic[4] = {'C', 'A', 'M', '1'};
static const uint8_t kPacketTypeCapture = 1;
static const uint8_t kPacketTypeStream = 2;
static const uint8_t kPacketTypeControlAck = 3;

static const uint32_t kSerialStreamIntervalMs = 100; //串口相机视频流发送周期
static const uint32_t kHttpStreamIntervalMs  = 30; //Http相机视频流发送周期
static const uint32_t kStreamLeaseTimeoutMs = 3000;
static const uint32_t kHttpWriteTimeoutMs = 1500;



static const size_t kMaxCommandLength = 64;
/// <summary>
/// 与图像包及停流 ACK 分离，让上位机能明确识别参数设置结果。
/// </summary>
static const uint8_t kPacketTypeSettingsResult = 4;

WebServer g_server(80);

static uint32_t g_serialFrameId = 0; //串口相机帧Id
static uint32_t g_httpFrameId = 0; //http相机帧Id

bool g_cameraReady = false;
bool g_protocolActive = false;
bool g_serialStreamEnabled = false;
bool g_httpStreamActive = false;
bool g_httpStreamStopRequested = false;

uint32_t g_lastSerialFrameAt = 0;
uint32_t g_lastStreamKeepaliveAt = 0;
String g_commandBuffer;
bool g_discardCommandUntilNewline = false;

static void writeUint32LE(uint32_t value)
{
    uint8_t bytes[4] = {
        static_cast<uint8_t>(value & 0xFF),
        static_cast<uint8_t>((value >> 8) & 0xFF),
        static_cast<uint8_t>((value >> 16) & 0xFF),
        static_cast<uint8_t>((value >> 24) & 0xFF)
    };
    Serial.write(bytes, sizeof(bytes));
}

//CRC增量实现
static uint16_t crc16Update(uint16_t crc, const uint8_t *data, size_t len)
{
    for(size_t i = 0; i < len; i++)
    {
        crc ^= static_cast<uint16_t>(data[i])<<8;
        for(int bit = 0; bit < 8; bit++)
        {
            crc = (crc & 0x8000) ? static_cast<uint16_t>((crc << 1) ^ 0x1021) : static_cast<uint16_t>(crc << 1); 
        }
    }
    return crc;
}

//发帧代码合并实现
static void writeSerialFrame(uint8_t type, uint32_t id, const uint8_t *payload, uint32_t len)
{
    uint8_t header[9];
    header[0] = type;
    header[1] = uint8_t(id);
    header[2] = uint8_t(id >> 8);
    header[3] = uint8_t(id >> 16); 
    header[4] = uint8_t(id >> 24);
    header[5] = uint8_t(len);      
    header[6] = uint8_t(len >> 8);
    header[7] = uint8_t(len >> 16);
    header[8] = uint8_t(len >> 24);

    uint16_t crc = crc16Update(0xFFFF, header, sizeof(header));
    if(len > 0)
    {
        crc = crc16Update(crc, payload, len);
    }

    const uint8_t trailer[2] = {uint8_t(crc & 0xFF), uint8_t(crc >> 8)};

    Serial.write(kPacketMagic, sizeof(kPacketMagic));
    Serial.write(header, sizeof(header));
    if(len > 0) Serial.write(payload, len);
    Serial.write(trailer, sizeof(trailer));
    Serial.flush();
}

static void sendControlAck(uint32_t requestId)
{
    writeSerialFrame(kPacketTypeControlAck, requestId, nullptr, 0);
}

static camera_fb_t *captureFrameWithRetry(uint8_t retries = 5, uint16_t delayMs = 120)
{
    if (!g_cameraReady) {
        return nullptr;
    }

    for (uint8_t i = 0; i < retries; ++i) {
        camera_fb_t *fb = esp_camera_fb_get();
        if (fb) {
            return fb;
        }
        delay(delayMs);
    }

    return nullptr;
}

static void discardFrames(uint8_t count, uint16_t delayMs)
{
    for (uint8_t i = 0; i < count; ++i) {
        camera_fb_t *fb = captureFrameWithRetry(2, delayMs);
        if (fb) {
            esp_camera_fb_return(fb);
        }
        delay(delayMs);
    }
}

/// <summary>
/// 两种传输共享设置逻辑；失败时尝试恢复旧参数，避免半应用状态。
/// 必须由当前单线程采集上下文调用，且调用时不能持有 camera_fb_t。
/// </summary>
static bool applySensorSettings(framesize_t size,
                                bool verticalFlip,
                                bool horizontalFlip)
{
    if (size != FRAMESIZE_QQVGA && size != FRAMESIZE_QVGA &&
        size != FRAMESIZE_VGA) {
        return false;
    }
    sensor_t *sensor = esp_camera_sensor_get();
    if (!g_cameraReady || !sensor) {
        return false;
    }

    const framesize_t oldSize = sensor->status.framesize;
    const int oldVFlip = sensor->status.vflip;
    const int oldHMirror = sensor->status.hmirror;
    // UI 的翻转相对于安装校正：正常方向为 vflip=0、hmirror=1。
    const int newVFlip = verticalFlip ? 1 : 0;
    const int newHMirror = horizontalFlip ? 0 : 1;
    if (oldSize == size && oldVFlip == newVFlip &&
        oldHMirror == newHMirror) {
        return true;
    }

    const bool success = sensor->set_framesize(sensor, size) == 0 &&
            sensor->set_vflip(sensor, newVFlip) == 0 &&
            sensor->set_hmirror(sensor, newHMirror) == 0;
    if (!success) {
        const int restoredSize = sensor->set_framesize(sensor, oldSize);
        const int restoredV = sensor->set_vflip(sensor, oldVFlip);
        const int restoredH = sensor->set_hmirror(sensor, oldHMirror);
        if (restoredSize != 0 || restoredV != 0 || restoredH != 0) {
            g_cameraReady = false;
        }
        return false;
    }

    discardFrames(2, 20); // 丢弃切换前后可能滞留的图像。
    return true;
}

/// <summary>
/// 使用二进制确认，避免普通文本污染串口图像协议。
/// </summary>
static void sendSettingsResult(uint32_t id, uint8_t status, uint8_t size, uint8_t v, uint8_t h)
{
    const uint8_t body[4] = {status, size, v, h};
    writeSerialFrame(kPacketTypeSettingsResult, id, body, sizeof(body));
}

/// <summary>
/// 严格校验整组参数后才应用；HTTP 占用时拒绝，避免跨链路改画面。
/// 无法识别请求号时返回保留编号 0，不能确认任何正常请求。
/// </summary>
static void handleSettingsCommand(const String &command)
{
    char idText[11] = {}, sizeText[8] = {}, vText[3] = {}, hText[3] = {}, extra;
    const int fields = sscanf(command.c_str(), "SETTINGS %10s %7s %2s %2s %c",
                              idText, sizeText, vText, hText, &extra);
    if (fields != 4 || strspn(idText, "0123456789") != strlen(idText)) {
        sendSettingsResult(0, 1, 0, 0, 0);
        return;
    }
    const unsigned long long value = strtoull(idText, nullptr, 10);
    if (value == 0 || value > 0xFFFFFFFFULL) {
        sendSettingsResult(0, 1, 0, 0, 0);
        return;
    }
    const uint32_t id = static_cast<uint32_t>(value);
    const uint8_t size = strcmp(sizeText, "QQVGA") == 0 ? 0 :
                         strcmp(sizeText, "QVGA") == 0 ? 1 :
                         strcmp(sizeText, "VGA") == 0 ? 2 : 255;
    const bool valid = size != 255 &&
            (strcmp(vText, "0") == 0 || strcmp(vText, "1") == 0) &&
            (strcmp(hText, "0") == 0 || strcmp(hText, "1") == 0);
    if (!valid || g_httpStreamActive) {
        sendSettingsResult(id, valid ? 2 : 1, 0, 0, 0);
        return;
    }
    const framesize_t frameSize = size == 0 ? FRAMESIZE_QQVGA :
                                  size == 1 ? FRAMESIZE_QVGA : FRAMESIZE_VGA;
    const bool v = vText[0] == '1', h = hText[0] == '1';
    const bool success = applySensorSettings(frameSize, v, h);
    sendSettingsResult(id, success ? 0 : 3, size, v, h);
}

static void sendSerialFrame(uint8_t packetType)
{
    if (!g_protocolActive || g_httpStreamActive) {
        return;
    }

    if (packetType == kPacketTypeCapture) {
        discardFrames(1, 60);
    }

    camera_fb_t *fb = captureFrameWithRetry();
    if (!fb) {
        return;
    }

    const uint32_t frameId = g_serialFrameId;
    writeSerialFrame(packetType, frameId, fb->buf, fb->len);
    g_serialFrameId++;

    esp_camera_fb_return(fb);
}

static void handleCommand(const String &command)
{
    if (command.startsWith("SETTINGS ")) 
    {
        handleSettingsCommand(command);
        return;
    }

    if (command == "PING") {
        Serial.println("PONG");
        return;
    }

    if (command.startsWith("STREAM_OFF ")) {
        const uint32_t requestId =
                static_cast<uint32_t>(command.substring(11).toInt());
        g_serialStreamEnabled = false;
        g_httpStreamStopRequested = g_httpStreamActive;
        sendControlAck(requestId);
        return;
    }

    if (command == "STREAM_OFF") {
        g_serialStreamEnabled = false;
        g_httpStreamStopRequested = g_httpStreamActive;
        sendControlAck(0);
        return;
    }

    // Do not let serial capture or streaming contend with an active HTTP stream.
    if (g_httpStreamActive) {
        return;
    }

    if (command == "CAPTURE") {
        sendSerialFrame(kPacketTypeCapture);
        return;
    }

    if (command == "STREAM_KEEPALIVE") {
        if (g_serialStreamEnabled) {
            g_lastStreamKeepaliveAt = millis();
        }
        return;
    }

    if (command == "STREAM_ON") {
        g_serialStreamEnabled = true;
        g_lastStreamKeepaliveAt = millis();
        g_lastSerialFrameAt = millis();
    }
}

static void pollSerialCommands()
{
    while (Serial.available() > 0) {
        const char ch = static_cast<char>(Serial.read());

        if (ch == '\r') {
            continue;
        }

        if (ch == '\n') {
            if (!g_discardCommandUntilNewline && !g_commandBuffer.isEmpty()) {
                handleCommand(g_commandBuffer);
            }
            g_commandBuffer = "";
            g_discardCommandUntilNewline = false;
            continue;
        }

        if (g_discardCommandUntilNewline) {
            continue;
        }

        if (g_commandBuffer.length() >= kMaxCommandLength) {
            g_commandBuffer = "";
            g_discardCommandUntilNewline = true;
            continue;
        }

        g_commandBuffer += ch;
    }
}

static bool writeClientBytes(WiFiClient &client,const uint8_t *data,size_t length)
{
    size_t sent = 0;
    const uint32_t startedAt = millis();

    while (sent < length && client.connected()) {
        const size_t chunkLength =
                min(static_cast<size_t>(1024), length - sent);
        const size_t written = client.write(data + sent, chunkLength);

        if (written > 0) {
            sent += written;
            continue;
        }

        if (millis() - startedAt >= kHttpWriteTimeoutMs) {
            return false;
        }
        delay(1);
    }

    return sent == length;
}

static bool writeClientText(WiFiClient &client, const String &text)
{
    return writeClientBytes(
                client,
                reinterpret_cast<const uint8_t *>(text.c_str()),
                text.length());
}

static void sendHttpError(int statusCode, const char *message)
{
    g_server.send(statusCode, "text/plain", message);
}

static void handleRoot()
{
    g_server.send(200, "text/plain",
                  "CamVision camera is ready. Use /capture or /stream.");
}

static void handleCapture()
{
    if (!g_cameraReady) {
        sendHttpError(503, "camera unavailable");
        return;
    }

    if (g_serialStreamEnabled || g_httpStreamActive) {
        sendHttpError(409, "camera is busy");
        return;
    }

    camera_fb_t *fb = captureFrameWithRetry();
    if (!fb) {
        sendHttpError(503, "capture failed");
        return;
    }

    WiFiClient client = g_server.client();
    client.setNoDelay(true);
    client.setTimeout(kHttpWriteTimeoutMs);

    const uint32_t frameLength = fb->len;
    char responseHeader[192];
    const int headerLength = snprintf(
                responseHeader,
                sizeof(responseHeader),
                "HTTP/1.1 200 OK\r\n"
                "Content-Type: image/jpeg\r\n"
                "Content-Length: %lu\r\n"
                "Cache-Control: no-store\r\n"
                "Connection: close\r\n\r\n",
                static_cast<unsigned long>(frameLength));

    bool okay = headerLength > 0 &&
            writeClientBytes(client,
                             reinterpret_cast<const uint8_t *>(responseHeader),
                             static_cast<size_t>(headerLength));

    if (okay) {
        okay = writeClientBytes(client, fb->buf, frameLength);
    }

    esp_camera_fb_return(fb);
    if (!okay) {
        client.stop();
    }
}

static bool sendMjpegFrame(WiFiClient &client)
{
    camera_fb_t *fb = captureFrameWithRetry(3, 60);
    if (!fb) {
        return false;
    }

    const uint32_t frameId = g_httpFrameId;
    const uint32_t frameLength = fb->len;
    char partHeader[192];
    const int headerLength = snprintf(
                partHeader,
                sizeof(partHeader),
                "--%s\r\n"
                "Content-Type: image/jpeg\r\n"
                "Content-Length: %lu\r\n"
                "X-Frame-Id: %lu\r\n\r\n",
                kStreamBoundary,
                static_cast<unsigned long>(frameLength),
                static_cast<unsigned long>(frameId));

    bool okay = headerLength > 0 &&
            writeClientBytes(client, reinterpret_cast<const uint8_t *>(partHeader), static_cast<size_t>(headerLength));

    if (okay) {
        okay = writeClientBytes(client, fb->buf, frameLength);
    }

    if (okay) {
        static const uint8_t kPartTerminator[] = {'\r', '\n'};
        okay = writeClientBytes(client, kPartTerminator, sizeof(kPartTerminator));
    }

    if(okay){
        g_httpFrameId++;
    }

    esp_camera_fb_return(fb);
    return okay;
}

static void handleStream()
{
    if (!g_cameraReady) {
        sendHttpError(503, "camera unavailable");
        return;
    }

    if (g_serialStreamEnabled || g_httpStreamActive) {
        sendHttpError(409, "camera is busy");
        return;
    }

    WiFiClient client = g_server.client();
    client.setNoDelay(true);
    client.setTimeout(kHttpWriteTimeoutMs);

    const String responseHeader =
            String("HTTP/1.1 200 OK\r\n") +
            "Content-Type: multipart/x-mixed-replace; boundary=" +
            kStreamBoundary +
            "\r\nCache-Control: no-store, no-cache, must-revalidate\r\n"
            "Pragma: no-cache\r\n"
            "Connection: close\r\n\r\n";

    if (!writeClientText(client, responseHeader)) {
        client.stop();
        return;
    }

    g_httpStreamActive = true;
    g_httpStreamStopRequested = false;

    uint32_t nextFrameAt = millis();
    while (client.connected() && !g_httpStreamStopRequested) {
        // Keep serial control responsive during the synchronous HTTP stream.
        pollSerialCommands();

        if (g_httpStreamStopRequested || !client.connected()) {
            break;
        }

        if (!sendMjpegFrame(client)) {
            break;
        }

        nextFrameAt += kHttpStreamIntervalMs;
        const int32_t remaining =
                static_cast<int32_t>(nextFrameAt - millis());
        if (remaining > 0) {
            delay(static_cast<uint32_t>(remaining));
        } else {
            nextFrameAt = millis();
        }
    }

    if (client.connected()) {
        const String closingBoundary =
                String("--") + kStreamBoundary + "--\r\n";
        writeClientText(client, closingBoundary);
    }

    client.stop();
    g_httpStreamActive = false;
    g_httpStreamStopRequested = false;
}

static void startHttpServer()
{
    WiFi.mode(WIFI_AP);
    WiFi.setSleep(false);

    if (!WiFi.softAP(kApSsid, kApPassword, 1, false, 1)) {
        Serial.println("SoftAP start failed");
        return;
    }

    g_server.on("/", HTTP_GET, handleRoot);
    g_server.on("/capture", HTTP_GET, handleCapture);
    g_server.on("/stream", HTTP_GET, handleStream);
    g_server.onNotFound([]() {
        g_server.send(404, "text/plain", "not found");
    });
    g_server.begin();

    Serial.print("SoftAP SSID: ");
    Serial.println(kApSsid);
    Serial.print("SoftAP IP: ");
    Serial.println(WiFi.softAPIP());
    Serial.println("HTTP endpoints: /capture, /stream");
}


void setup()
{
    Serial.begin(115200);
    delay(1000);

    Serial.printf("PSRAM found: %s\n", psramFound() ? "YES" : "NO");
    Serial.printf("Free heap: %u\n", ESP.getFreeHeap());
    Serial.printf("Free PSRAM: %u\n", ESP.getFreePsram());

    camera_config_t config = {};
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
    config.pin_sccb_sda = SIOD_GPIO_NUM;
    config.pin_sccb_scl = SIOC_GPIO_NUM;
    config.pin_pwdn = PWDN_GPIO_NUM;
    config.pin_reset = RESET_GPIO_NUM;
    config.xclk_freq_hz = 20000000;
    config.pixel_format = PIXFORMAT_JPEG;
    config.frame_size = FRAMESIZE_VGA;
    config.jpeg_quality = 15;
    config.fb_count = 1;
    config.grab_mode = CAMERA_GRAB_WHEN_EMPTY;
    config.fb_location = psramFound() ? CAMERA_FB_IN_PSRAM : CAMERA_FB_IN_DRAM;

    Serial.println("Camera Init...");
    const esp_err_t cameraError = esp_camera_init(&config);
    if (cameraError != ESP_OK) {
        Serial.printf("Camera Init Failed: 0x%x\n", cameraError);
    } else {
        g_cameraReady = true;
        Serial.println("Camera Init Success");

        sensor_t *sensor = esp_camera_sensor_get();
        if (sensor) {
            if(sensor->set_framesize(sensor, FRAMESIZE_QQVGA) != 0)
            {
                g_cameraReady = false;
            }
            sensor->set_vflip(sensor, 0);
            sensor->set_hmirror(sensor, 1);
            sensor->set_special_effect(sensor, 0);
            sensor->set_saturation(sensor, 0);
            sensor->set_whitebal(sensor, 1);
            sensor->set_awb_gain(sensor, 1);
        }

        discardFrames(5, 120);
        g_protocolActive = true;
    }

    g_lastSerialFrameAt = millis();
    
}

void loop()
{
    static bool httpStarted = false;
    if(!httpStarted)
    {
        httpStarted = true;
        startHttpServer();
    }

    pollSerialCommands();
    g_server.handleClient();

    const uint32_t now = millis();
    if (g_serialStreamEnabled &&
        now - g_lastStreamKeepaliveAt > kStreamLeaseTimeoutMs) {
        g_serialStreamEnabled = false;
    }

    if (g_serialStreamEnabled &&
        now - g_lastSerialFrameAt >= kSerialStreamIntervalMs) {
        g_lastSerialFrameAt = now;
        sendSerialFrame(kPacketTypeStream);
    }

    delay(2);
}
