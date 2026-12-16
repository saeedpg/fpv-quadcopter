#include "esp_http_server.h"
#include "esp_camera.h"
#include "img_converters.h"
#include "esp32-hal-ledc.h"
#include <stdlib.h>
#include <string.h>
#include <stdio.h>

extern int gpM1_FL;
extern int gpM2_FR;
extern int gpM3_RL;
extern int gpM4_RR;

extern volatile int targetThrottle;
extern volatile int targetYawCmd;
extern volatile int targetPitchCmd;
extern volatile int targetRollCmd;
extern volatile int motorPwmOut[4];

static const uint32_t PWM_FREQ_HZ  = 10000;
static const uint8_t  PWM_RES_BITS = 8; // محدوده 0 تا 255
static bool motorsReady = false;

static int clampValue(int value, int minVal, int maxVal) {
    if (value < minVal) return minVal;
    if (value > maxVal) return maxVal;
    return value;
}

static void setupMotors() {
    if (motorsReady) return;

    int pins[4] = {gpM1_FL, gpM2_FR, gpM3_RL, gpM4_RR};
    for (int i = 0; i < 4; i++) {
        pinMode(pins[i], OUTPUT);
#if defined(ESP_ARDUINO_VERSION_MAJOR) && (ESP_ARDUINO_VERSION_MAJOR >= 3)
        ledcAttach(pins[i], PWM_FREQ_HZ, PWM_RES_BITS);
        ledcWrite(pins[i], 0);
#else
        analogWriteFrequency(pins[i], PWM_FREQ_HZ);
        analogWriteResolution(pins[i], PWM_RES_BITS);
        analogWrite(pins[i], 0);
#endif
    }
    motorsReady = true;
}

#define MJPEG_BOUNDARY "123456789000000000000987654321"
static const char* MJPEG_TYPE     = "multipart/x-mixed-replace;boundary=" MJPEG_BOUNDARY;
static const char* MJPEG_BOUNDARY_CRLF = "\r\n--" MJPEG_BOUNDARY "\r\n";
static const char* MJPEG_HEADER   = "Content-Type: image/jpeg\r\nContent-Length: %u\r\n\r\n";

static httpd_handle_t controlServer = NULL;
static httpd_handle_t streamServer  = NULL;

static esp_err_t handleControlRequest(httpd_req_t *req) {
    setupMotors();

    char query[96] = {0};
    char bufT[12] = {0}, bufY[12] = {0}, bufP[12] = {0}, bufR[12] = {0};

    if (httpd_req_get_url_query_str(req, query, sizeof(query)) == ESP_OK) {
        httpd_query_key_value(query, "t", bufT, sizeof(bufT));
        httpd_query_key_value(query, "y", bufY, sizeof(bufY));
        httpd_query_key_value(query, "p", bufP, sizeof(bufP));
        httpd_query_key_value(query, "r", bufR, sizeof(bufR));
    }

    int t = clampValue(atoi(bufT), 0, 255);
    int y = clampValue(atoi(bufY), -100, 100);
    int p = clampValue(atoi(bufP), -100, 100);
    int r = clampValue(atoi(bufR), -100, 100);

    targetThrottle = t;
    targetYawCmd   = y;
    targetPitchCmd = p;
    targetRollCmd  = r;

    if (t < 10) {
#if defined(ESP_ARDUINO_VERSION_MAJOR) && (ESP_ARDUINO_VERSION_MAJOR >= 3)
        ledcWrite(gpM1_FL, 0);
        ledcWrite(gpM2_FR, 0);
        ledcWrite(gpM3_RL, 0);
        ledcWrite(gpM4_RR, 0);
#else
        analogWrite(gpM1_FL, 0);
        analogWrite(gpM2_FR, 0);
        analogWrite(gpM3_RL, 0);
        analogWrite(gpM4_RR, 0);
#endif
    }

    httpd_resp_set_type(req, "text/plain");
    httpd_resp_set_hdr(req, "Access-Control-Allow-Origin", "*");

    char response[64];
    snprintf(response, sizeof(response), "M:%d,%d,%d,%d",
             motorPwmOut[0], motorPwmOut[1], motorPwmOut[2], motorPwmOut[3]);
    return httpd_resp_send(req, response, strlen(response));
}

static esp_err_t handleSnapshotRequest(httpd_req_t *req) {
    camera_fb_t *fb = esp_camera_fb_get();
    if (!fb) {
        httpd_resp_send_500(req);
        return ESP_FAIL;
    }

    httpd_resp_set_type(req, "image/jpeg");
    httpd_resp_set_hdr(req, "Access-Control-Allow-Origin", "*");

    esp_err_t res = ESP_OK;
    if (fb->format == PIXFORMAT_JPEG) {
        res = httpd_resp_send(req, (const char *)fb->buf, fb->len);
    } else {
        uint8_t *jpgBuf = NULL;
        size_t jpgLen = 0;
        if (frame2jpg(fb, 80, &jpgBuf, &jpgLen)) {
            res = httpd_resp_send(req, (const char *)jpgBuf, jpgLen);
            free(jpgBuf);
        } else {
            res = ESP_FAIL;
        }
    }

    esp_camera_fb_return(fb);
    return res;
}

static esp_err_t handleStreamRequest(httpd_req_t *req) {
    esp_err_t res = httpd_resp_set_type(req, MJPEG_TYPE);
    if (res != ESP_OK) return res;
    httpd_resp_set_hdr(req, "Access-Control-Allow-Origin", "*");

    char partHeader[64];

    while (true) {
        camera_fb_t *fb = esp_camera_fb_get();
        if (!fb) {
            res = ESP_FAIL;
            break;
        }

        uint8_t *jpgBuf = NULL;
        size_t jpgLen = 0;
        bool needFree = false;

        if (fb->format == PIXFORMAT_JPEG) {
            jpgBuf = fb->buf;
            jpgLen = fb->len;
        } else {
            if (!frame2jpg(fb, 80, &jpgBuf, &jpgLen)) {
                esp_camera_fb_return(fb);
                res = ESP_FAIL;
                break;
            }
            needFree = true;
        }

        res = httpd_resp_send_chunk(req, MJPEG_BOUNDARY_CRLF, strlen(MJPEG_BOUNDARY_CRLF));
        if (res == ESP_OK) {
            size_t hlen = snprintf(partHeader, sizeof(partHeader), MJPEG_HEADER, (unsigned int)jpgLen);
            res = httpd_resp_send_chunk(req, partHeader, hlen);
        }
        if (res == ESP_OK) {
            res = httpd_resp_send_chunk(req, (const char *)jpgBuf, jpgLen);
        }

        if (needFree && jpgBuf) {
            free(jpgBuf);
        }
        esp_camera_fb_return(fb);

        if (res != ESP_OK) break;
    }

    return res;
}

void startCameraServer() {
    setupMotors();

    httpd_config_t config = HTTPD_DEFAULT_CONFIG();
    config.server_port = 80;
    config.ctrl_port   = 32768;

    httpd_uri_t ctrlUri     = { .uri = "/ctrl",    .method = HTTP_GET, .handler = handleControlRequest,  .user_ctx = NULL };
    httpd_uri_t snapshotUri = { .uri = "/capture", .method = HTTP_GET, .handler = handleSnapshotRequest, .user_ctx = NULL };
    httpd_uri_t streamUri   = { .uri = "/stream",  .method = HTTP_GET, .handler = handleStreamRequest,   .user_ctx = NULL };

    if (httpd_start(&controlServer, &config) == ESP_OK) {
        httpd_register_uri_handler(controlServer, &ctrlUri);
        httpd_register_uri_handler(controlServer, &snapshotUri);
    }

    config.server_port += 1; // پورت 81 برای استریم MJPEG
    config.ctrl_port   += 1;
    if (httpd_start(&streamServer, &config) == ESP_OK) {
        httpd_register_uri_handler(streamServer, &streamUri);
    }
}
