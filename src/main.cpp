// Note from Dave:
//
// This is a bare minimum code stripped from other functions to make it easier to test.
//
// This only includes the ff components:
// - Raw ultrasonic sensor reading
// - Different filters
// - Timezone handling
// - MQTT and AWS IoT connection handling
//
// This system processes raw ultrasonic readings (A0221AM)
// to reduce noise, remove bad echoes, and extract usable water level.
//
// Coastal conditions introduce:
// - Wave motion (real signal variation)
// - Environmental noise (wind, spray)
// - Outliers (false echoes, multipath)
//
// Here are my observations on various way of processing the sensor 
// data (w/ guidance from ChatGPT):
//
// ------------------------------------------------------------
// 1. MEDIAN FILTER
// ------------------------------------------------------------
// Description:
// - Selects the middle value from a sorted window (e.g., 5 samples)
//
// Behavior:
// - Removes extreme outliers effectively (spikes from bad echoes)
// - Does NOT significantly smooth continuous noise
//
// Use Case:
// - First-stage filter to clean ultrasonic readings
//
// Pros:
// + Very robust to outliers
// + Simple and fast (good for ESP32)
//
// Cons:
// - Output can be "steppy"
// - Does not smooth wave-induced noise
//
//
// ------------------------------------------------------------
// 2. MEAN (AVERAGE)
// ------------------------------------------------------------
// Description:
// - Computes the average of N samples
//
// Behavior:
// - Smooths small random noise
// - Strongly affected by outliers
//
// Use Case:
// - Works only in clean environments with no spikes
//
// Pros:
// + Simple implementation
// + Good for Gaussian noise
//
// Cons:
// - Bad echoes (large spikes) distort output
// - Waves can bias results
//
//
// ------------------------------------------------------------
// 3. MODE
// ------------------------------------------------------------
// Description:
// - Returns the most frequent value in a dataset
//
// Behavior:
// - Works only when values repeat exactly
//
// Use Case:
// - Suitable for discrete/categorical data (NOT sensors)
//
// Pros:
// + Useful for digital/discrete signals
//
// Cons:
// - Ultrasonic data is continuous (floating-point)
// - Values rarely repeat → unstable or meaningless
//
//
// ------------------------------------------------------------
// 4. MEDIAN + EXPONENTIAL MOVING AVERAGE (EMA)
// ------------------------------------------------------------
// Description:
// - Two-stage filter:
//   Step 1: Median → removes outliers
//   Step 2: EMA → smooths remaining noise
//
// EMA Formula:
//   filtered = prev + alpha * (current - prev)
//
// Behavior:
// - Rejects bad echoes (median)
// - Smooths wave motion (EMA)
// - Tracks slow trends (tide)
//
// Pros:
// + Robust against spikes and noise
// + Smooth output without excessive delay
// + Low computational cost (ESP32-friendly)
//
// Cons:
// - Slight lag depending on alpha
// - Requires tuning
//
// Parameters:
// - Median window: 3–5 samples
// - EMA alpha:
//     lower (0.1–0.3) → smoother but more lag
//     higher (0.3–0.5) → more responsive but less smooth

#include <Arduino.h>
#include <ArduinoJson.h>
#include <NTPClient.h>
#include <PubSubClient.h>
#include <WiFi.h>
#include <WiFiClientSecure.h>
#include <WiFiUdp.h>

#define WIFI_SSID "KT_TPLink"
#define WIFI_PASSWORD "J@yGsumm!t"

#define AWS_IOT_ENDPOINT "a68bn74ibyvu1-ats.iot.ap-southeast-1.amazonaws.com"
#define AWS_IOT_PORT 8883

#define WIFI_MAX_RECONNECT_ATTEMPTS 5
#define TIME_SYNC_MAX_ATTEMPTS 5
#define PUB_SUB_CLIENT_MAX_RECONNECT_ATTEMPTS 5

#define TRIGGER_PIN_1 33
#define ECHO_PIN_1 32

#define MEDIAN_FILTER_SIZE 5
#define EMA_ALPHA 0.5f
#define SENSOR_READ_INTERVAL_MS 500

// Default Amazon Root CA 1
static const char AWS_CERT_CA[] PROGMEM = R"EOF(
-----BEGIN CERTIFICATE-----
MIIDQTCCAimgAwIBAgITBmyfz5m/jAo54vB4ikPmljZbyjANBgkqhkiG9w0BAQsF
ADA5MQswCQYDVQQGEwJVUzEPMA0GA1UEChMGQW1hem9uMRkwFwYDVQQDExBBbWF6
b24gUm9vdCBDQSAxMB4XDTE1MDUyNjAwMDAwMFoXDTM4MDExNzAwMDAwMFowOTEL
MAkGA1UEBhMCVVMxDzANBgNVBAoTBkFtYXpvbjEZMBcGA1UEAxMQQW1hem9uIFJv
b3QgQ0EgMTCCASIwDQYJKoZIhvcNAQEBBQADggEPADCCAQoCggEBALJ4gHHKeNXj
ca9HgFB0fW7Y14h29Jlo91ghYPl0hAEvrAIthtOgQ3pOsqTQNroBvo3bSMgHFzZM
9O6II8c+6zf1tRn4SWiw3te5djgdYZ6k/oI2peVKVuRF4fn9tBb6dNqcmzU5L/qw
IFAGbHrQgLKm+a/sRxmPUDgH3KKHOVj4utWp+UhnMJbulHheb4mjUcAwhmahRWa6
VOujw5H5SNz/0egwLX0tdHA114gk957EWW67c4cX8jJGKLhD+rcdqsq08p8kDi1L
93FcXmn/6pUCyziKrlA4b9v7LWIbxcceVOF34GfID5yHI9Y/QCB/IIDEgEw+OyQm
jgSubJrIqg0CAwEAAaNCMEAwDwYDVR0TAQH/BAUwAwEB/zAOBgNVHQ8BAf8EBAMC
AYYwHQYDVR0OBBYEFIQYzIU07LwMlJQuCFmcx7IQTgoIMA0GCSqGSIb3DQEBCwUA
A4IBAQCY8jdaQZChGsV2USggNiMOruYou6r4lK5IpDB/G/wkjUu0yKGX9rbxenDI
U5PMCCjjmCXPI6T53iHTfIUJrU6adTrCC2qJeHZERxhlbI1Bjjt/msv0tadQ1wUs
N+gDS63pYaACbvXy8MWy7Vu33PqUXHeeE6V/Uq2V8viTO96LXFvKWlJbYK8U90vv
o/ufQJVtMVT8QtPHRh8jrdkPSHCa2XV4cdFyQzR1bldZwgJcJmApzyMZFo6IQ6XU
5MsI+yMRQ+hDKXJioaldXgjUkK642M4UwtBV8ob2xJNDd2ZhwLnoQdeXeGADbkpy
rqXRfboQnoZsG4q5WTP468SQvvG5
-----END CERTIFICATE-----
)EOF";

// Default Device Certificate
static const char AWS_CERT_CRT[] PROGMEM = R"KEY(
-----BEGIN CERTIFICATE-----
MIIDWTCCAkGgAwIBAgIUGgjhWJGrAuvqz9vwyqjHY/IT6wYwDQYJKoZIhvcNAQEL
BQAwTTFLMEkGA1UECwxCQW1hem9uIFdlYiBTZXJ2aWNlcyBPPUFtYXpvbi5jb20g
SW5jLiBMPVNlYXR0bGUgU1Q9V2FzaGluZ3RvbiBDPVVTMB4XDTI1MDQyODA2MjEx
MFoXDTQ5MTIzMTIzNTk1OVowHjEcMBoGA1UEAwwTQVdTIElvVCBDZXJ0aWZpY2F0
ZTCCASIwDQYJKoZIhvcNAQEBBQADggEPADCCAQoCggEBAJmatgesOwK7mIuh3W0q
q6JIcnplKL73N+UCpHbfrWvaupxi2zVWclMO1Bl+BfeOKZ0TacSIG35nYlwmez4w
Toix6kZk1TjqH/M2KV4hfaaHUdQsXxSmefMDXk8PADUuO6TKNj5SMwJnQNqWNF9C
eAfjy211yI3l0dy8hVWp5NRkoyF6znXohm+KVa9wmh/NIoQla/YPaV8ujox+uJrZ
Qznp7+eFeiskEEFXGetGXUpmbiLGnSwFRuV8GEChRD73aRTXlrKBmHiWUnD8MxFr
ytFu1QwZfzr9yjD6KfVFTXOfjFSRYvFtTwXdPHXZQC1C99pYPk0j1diTCADW+iYS
6RcCAwEAAaNgMF4wHwYDVR0jBBgwFoAUmHb/MJZBZqEcUG76HzgO4jiU8BMwHQYD
VR0OBBYEFAmnurIgzWlVUwgXcPKLLoDptwhqMAwGA1UdEwEB/wQCMAAwDgYDVR0P
AQH/BAQDAgeAMA0GCSqGSIb3DQEBCwUAA4IBAQAHvf2ytMMGzmRFNne1K0b5EuMG
sWFUYpw+hbvf0PtvzQr2Jo8TnVEZn+bX4LWZj5Vro3jbZvf28tokvftCIKvhOyAH
/+RPfs3vy9wVD5e+p6kbY9quns+r9XcNOKiMXPkEpb2KJeQssGVLw7pgLPKRvQdf
DXWPD5tBmrhSwmKT1aDBTRvCl9omvwuH4//ZsQNMZUjIdHgceFtSb++p63mcAr5E
b1EoGNPSjW7ShusxDs3Zy7J5rl9rongIKqSX5haExOSfFdbaGaKvOSvbdi7eyLxN
J97E8OlhbLejEBquQRumsrQ2iy7bP5V8ZRnZfGf+yq/99xbutvShueNK7RPj
-----END CERTIFICATE-----
)KEY";

// Default Device Private Key
static const char AWS_CERT_PRIVATE[] PROGMEM = R"KEY(
-----BEGIN RSA PRIVATE KEY-----
MIIEogIBAAKCAQEAmZq2B6w7AruYi6HdbSqrokhyemUovvc35QKkdt+ta9q6nGLb
NVZyUw7UGX4F944pnRNpxIgbfmdiXCZ7PjBOiLHqRmTVOOof8zYpXiF9podR1Cxf
FKZ58wNeTw8ANS47pMo2PlIzAmdA2pY0X0J4B+PLbXXIjeXR3LyFVank1GSjIXrO
deiGb4pVr3CaH80ihCVr9g9pXy6OjH64mtlDOenv54V6KyQQQVcZ60ZdSmZuIsad
LAVG5XwYQKFEPvdpFNeWsoGYeJZScPwzEWvK0W7VDBl/Ov3KMPop9UVNc5+MVJFi
8W1PBd08ddlALUL32lg+TSPV2JMIANb6JhLpFwIDAQABAoIBABe/R20gP29IuWi8
+ZKrCiXotWoewZHkfou1QN/v7MvD4R3UWreASeR1Ym0egqWnIN/b5Hox4K5GJXrB
qEQRC9MuTl3bsOs/pvje4r5exyI7wXbf9UMoCap8VtQ6KXoPT8FGUeSIqMIyXGBu
4GHp0MzHdufRUdQ+N5e8vZBk16/OMehW6KBwowXfzXof3J322bopc4Goapxb43zG
eobYyVBV6Mn3gNnEJRSOxgaysnBLwioq8ylZzoNFoNDSTHLIUlMaU8tyqOrshudg
ERZi6xPOBL5GJbDS8BIBHWKRgwPRxChSqPIx5IO8fGponFj10vMsQll0ya8CCjFN
4UtoCIECgYEAyMt8SySaU3evyEhQxmYRI+w3lhpQ4/Q7tilPJX67QxOoQQYGZc+r
AA7GB4q84Rx3m25SIJbTcEdmpUHE62MAKLy0q82D4SX25C5uYaZSgQYwV6SdlAbf
TMnXQUp/Ko8rvwpuTb3HD/orwk2WaekG5EqhyiZPEEQNHwv/qfrdyYcCgYEAw9XS
bH4/dQB5V+PoK+jyEpQ12m3JVBP4AOXqXLPvgZYn++VuOzxRxxvufhOBrJ2OJFFH
++sThaLub39WgPSBYWhKXHKfnU8MiSVfNwdYuH5OJCfXLqP7s1koyT5brIKzrRkM
g1eOoSO4wAWRzQekLTT5uaRGmAEtCu5e+qJuh/ECgYBY8LE0g5kMIbauC0IkLy+m
bspMZYmw/wy36mJRZGpEEt/zNVz+GddPpjuXOZ/iQn7ETUB5iPVNBYN07cXw0aBP
aw7IDrc8sllCx0JDZK2k0v30xEi8ObMNS1ZaaEodqt8gttkW/FnBPPnHDiDy9rID
yv8REJjyxoHdX642N5Wn3wKBgHY0rEy8b4UqAhRhBpTqiKNaPp9XwTw0yW+RV8MZ
ASpQ/lV3iO/MWvg6Ddyf3ZfZiiC1xyNyI1h4nj9Ct24jJ60qDCh9L4b+XeyyWCSZ
FJ5X7sa4HZSTeqwo1wuRzjf0tIt5ISpuQTNWon+VXQpK4HhBD7NUSyAZJZ0BgOb8
AIehAoGABkHO9QAn6EsdjFFviG7Uo8CRUVQ9Y+xsE/7Uv77pbyVAoNW8cCAx61qW
UHlZIjCDCOfIFOuk8TpOA1samXbnC0ahlI7+AcSG6CfMNmwQMed6gjkQdFhzzaQ1
kUL9OxuAa+W0FEWG/+R8KMMWigBcjtAOHqZqJ+t1+pcYOcLil3s=
-----END RSA PRIVATE KEY-----
)KEY";

char _deviceId[20];
char _awsCommandTopic[50];
char _awsDataTopic[50];
char _awsResponseTopic[50];

float _sensor1MedianBuffer[MEDIAN_FILTER_SIZE];
float _sensor2MedianBuffer[MEDIAN_FILTER_SIZE];
int _medianBufferIndex = 0;

float _sensor1EMA = 0.0f;
float _sensor2EMA = 0.0f;
bool _emaInitialized = false;

unsigned long _lastSensorReadTime = 0;

WiFiUDP ntpUDP;
NTPClient timeClient(ntpUDP, "pool.ntp.org");
WiFiClientSecure wifiClient;
PubSubClient pubSubClient(wifiClient);

void setupDeviceId()
{
  uint64_t mac = ESP.getEfuseMac();
  sprintf(_deviceId, "KT-%04X%08X",
          (uint16_t)(mac >> 32),
          (uint32_t)mac);

  Serial.printf("Device ID: %s\n", _deviceId);
}

void setupAwsTopics()
{
  snprintf(_awsCommandTopic, sizeof(_awsCommandTopic), "kloudtrack/%s/command", _deviceId);
  snprintf(_awsDataTopic, sizeof(_awsDataTopic), "kloudtrack/%s/data", _deviceId);
  snprintf(_awsResponseTopic, sizeof(_awsResponseTopic), "kloudtrack/%s/response", _deviceId);

  Serial.printf("AWS Command Topic: %s\n", _awsCommandTopic);
  Serial.printf("AWS Data Topic: %s\n", _awsDataTopic);
  Serial.printf("AWS Response Topic: %s\n", _awsResponseTopic);
}

void setupTimeClient()
{
  // This is actually +8 UTC, but the NTPClient library uses the
  // opposite sign convention for time offsets.
  setenv("TZ", "UTC-8", 1);
  tzset();

  timeClient.begin();
}

int updateTimeClient()
{
  Serial.println("Updating time client...");

  int updateAttempts = 0;
  while (!timeClient.update())
  {
    timeClient.forceUpdate();
    updateAttempts++;

    if (updateAttempts > TIME_SYNC_MAX_ATTEMPTS)
    {
      Serial.println("Failed to update time client after maximum attempts");
      return -1;
    }

    delay(1000);
  }

  Serial.println("Time client updated successfully");
  return 0;
}

String getRfc3339Timestamp()
{
  time_t rawTime = timeClient.getEpochTime();
  struct tm *timeInfo = localtime(&rawTime);

  char buffer[30];
  strftime(buffer, sizeof(buffer), "%Y-%m-%dT%H:%M:%S%z", timeInfo);
  return String(buffer);
}

float applyMedianFilter(float newValue, float *buffer)
{
  buffer[_medianBufferIndex] = newValue;
  _medianBufferIndex = (_medianBufferIndex + 1) % MEDIAN_FILTER_SIZE;

  // Copy buffer to temporary array for sorting
  float tempBuffer[MEDIAN_FILTER_SIZE];
  memcpy(tempBuffer, buffer, sizeof(tempBuffer));

  // Sort values (simple bubble sort for small array)
  for (int i = 0; i < MEDIAN_FILTER_SIZE - 1; i++)
  {
    for (int j = 0; j < MEDIAN_FILTER_SIZE - i - 1; j++)
    {
      if (tempBuffer[j] > tempBuffer[j + 1])
      {
        float temp = tempBuffer[j];
        tempBuffer[j] = tempBuffer[j + 1];
        tempBuffer[j + 1] = temp;
      }
    }
  }

  return tempBuffer[MEDIAN_FILTER_SIZE / 2];
}

float applyEMAFilter(float newValue, float &emaValue)
{
  if (!_emaInitialized)
  {
    emaValue = newValue;
    _emaInitialized = true;
    return newValue;
  }

  emaValue = (EMA_ALPHA * newValue) + ((1.0f - EMA_ALPHA) * emaValue);
  return emaValue;
}

void pubSubClientCallback(char *topic, byte *payload, unsigned int length)
{
  Serial.print("Message arrived [");
  Serial.print(topic);
  Serial.print("] ");
  for (int i = 0; i < length; i++)
  {
    Serial.print((char)payload[i]);
  }
  Serial.println();
}

int connectWifi()
{
  WiFi.mode(WIFI_STA);
  WiFi.begin(WIFI_SSID, WIFI_PASSWORD);

  Serial.printf("Connecting to WiFi SSID: %s\n", WIFI_SSID);

  int connectAttempts = 0;
  while (WiFi.status() != WL_CONNECTED)
  {
    connectAttempts++;
    Serial.printf("WiFi connection attempt %d/%d...\n", connectAttempts, WIFI_MAX_RECONNECT_ATTEMPTS);

    if (connectAttempts >= WIFI_MAX_RECONNECT_ATTEMPTS)
    {
      Serial.println("Failed to connect to WiFi after maximum attempts");
      return -1;
    }

    delay(5000);
  }

  Serial.println("WiFi connected");

  wifiClient.setCACert(AWS_CERT_CA);
  wifiClient.setCertificate(AWS_CERT_CRT);
  wifiClient.setPrivateKey(AWS_CERT_PRIVATE);

  return 0;
}

void setupPubSubClient()
{
  pubSubClient.setServer(AWS_IOT_ENDPOINT, AWS_IOT_PORT);
  pubSubClient.setCallback(pubSubClientCallback);
}

int connectPubSubClient()
{
  if (!WiFi.isConnected())
  {
    Serial.println("WiFi not connected");
    return -1;
  }

  if (pubSubClient.connected())
  {
    return 0;
  }

  int connectAttempts = 0;
  while (!pubSubClient.connected())
  {
    connectAttempts++;
    Serial.printf("Attempting MQTT connection (attempt %d/%d)...\n", connectAttempts, PUB_SUB_CLIENT_MAX_RECONNECT_ATTEMPTS);

    if (pubSubClient.connect(_deviceId))
    {
      Serial.println("MQTT connected");

      if (!pubSubClient.subscribe(_awsCommandTopic))
      {
        Serial.println("Failed to subscribe to command topic");
        return -1;
      }

      if (!pubSubClient.subscribe(_awsDataTopic))
      {
        Serial.println("Failed to subscribe to data topic");
        return -1;
      }

      if (!pubSubClient.subscribe(_awsResponseTopic))
      {
        Serial.println("Failed to subscribe to response topic");
        return -1;
      }

      return 0;
    }

    Serial.print("MQTT connection failed, rc=");
    Serial.print(pubSubClient.state());

    if (connectAttempts >= PUB_SUB_CLIENT_MAX_RECONNECT_ATTEMPTS)
    {
      Serial.println("Failed to connect to MQTT broker after maximum attempts");
      return -1;
    }

    Serial.println(" Retrying in 5 seconds...");
    delay(5000);
  }

  return 0;
}

void setupUltrasonicSensor(int triggerPin, int echoPin)
{
  pinMode(triggerPin, OUTPUT);
  pinMode(echoPin, INPUT);
}

float readUltrasonicSensor(int triggerPin, int echoPin)
{
  digitalWrite(triggerPin, LOW);
  delayMicroseconds(2);

  digitalWrite(triggerPin, HIGH);
  delayMicroseconds(15);

  digitalWrite(triggerPin, LOW);

  long duration1 = pulseIn(echoPin, HIGH);
  return duration1 * 0.0343 / 2;
}

float calculateMean(float const *buffer)
{
  float sum = 0.0f;
  for (int i = 0; i < MEDIAN_FILTER_SIZE; i++)
  {
    sum += buffer[i];
  }
  return sum / MEDIAN_FILTER_SIZE;
}

float calculateMode(float const *buffer)
{
  float mode = buffer[0];
  int maxCount = 0;

  for (int i = 0; i < MEDIAN_FILTER_SIZE; i++)
  {
    int count = 0;
    for (int j = 0; j < MEDIAN_FILTER_SIZE; j++)
    {
      if (buffer[i] == buffer[j])
      {
        count++;
      }
    }
    if (count > maxCount)
    {
      maxCount = count;
      mode = buffer[i];
    }
  }

  return mode;
}

void setup()
{
  Serial.begin(115200);

  setupDeviceId();
  setupAwsTopics();

  connectWifi();

  setupTimeClient();
  updateTimeClient();

  setupPubSubClient();
  if (connectPubSubClient() != 0)
  {
    Serial.println("Exiting setup due to MQTT connection failure");
  }

  setupUltrasonicSensor(TRIGGER_PIN_1, ECHO_PIN_1);
}

void loop()
{
  pubSubClient.loop();

  unsigned long currentTime = millis();
  if (currentTime - _lastSensorReadTime >= SENSOR_READ_INTERVAL_MS)
  {
    _lastSensorReadTime = currentTime;

    float rawValue = readUltrasonicSensor(TRIGGER_PIN_1, ECHO_PIN_1);
    float medianFiltered = applyMedianFilter(rawValue, _sensor1MedianBuffer);
    float emaFiltered = applyEMAFilter(medianFiltered, _sensor1EMA);
    float meanValue = calculateMean(_sensor1MedianBuffer);
    float modeValue = calculateMode(_sensor1MedianBuffer);

    Serial.printf("%s - Raw: %.2f cm, Median: %.2f cm, Mean: %.2f cm, Mode: %.2f cm, EMA: %.2f cm\n",
                  getRfc3339Timestamp().c_str(), rawValue, medianFiltered, meanValue, modeValue, emaFiltered);

    // This doc includes:
    // Station ID
    // Start timestamp
    // End timestamp
    // Sample interval
    // Sample count
    // Minimum
    // Maximum
    // Mode
    // Median
    // Frequent range
    // StaticJsonDocument<200> jsonDoc;
    // jsonDoc["deviceId"] = _deviceId;
    // char payload[256];
    // serializeJson(jsonDoc, payload);

    // if (pubSubClient.connected())
    // {
    //   if (pubSubClient.publish(_awsDataTopic, payload))
    //   {
    //     Serial.printf("Published to %s: %s\n", _awsDataTopic, payload);
    //   }
    //   else
    //   {
    //     Serial.println("Failed to publish sensor data");
    //   }
    // }
    // else
    // {
    //   Serial.println("MQTT not connected, attempting to reconnect...");
    //   connectPubSubClient();
    // }
  }
}