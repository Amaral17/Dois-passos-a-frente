#include <MAX30105.h>
#include "filters.h"
#include <WiFi.h>
#include <HTTPClient.h>
#include <WiFiClientSecure.h>
#include <UrlEncode.h>   // biblioteca "UrlEncode" (ESP32 não traz urlEncode embutido)

const unsigned long kStartupDelayMs = 80000UL;  // 1 minuto antes de poder alertar

const char *ssid = "sua rede";
const char *password = "sua senha";
String phoneNumber = "seu numero"; 
String apiKey = "sua api";  // Sua chave de API do CallMeBot

// Limites de alerta
const int kBpmMax = 100;
const int kBpmMin = 50;
const float kSpo2Min = 70.0;

// Evita alarme falso e spam
const int kAlertConsecutive = 3;                  // leituras ruins seguidas
const unsigned long kAlertCooldownMs = 300000UL;  // 5 min entre alertas
int abnormalCount = 0;
unsigned long lastAlert = 0;

#define SDA 21
#define SCL 22

// Sensor (ajuste para o seu tipo de sensor)
MAX30105 sensor;
const auto kSamplingRate = sensor.SAMPLING_RATE_400SPS;
const float kSamplingFrequency = 400.0;

// Limiar e tempo de espera para detecção do dedo
const unsigned long kFingerThreshold = 10000;
const unsigned int kFingerCooldownMs = 500;

// Limiar de detecção de borda (diminua para o MAX30100)
const float kEdgeThreshold = -2000.0;

// Filtros
const float kLowPassCutoff = 5.0;
const float kHighPassCutoff = 0.5;

// Média
const bool kEnableAveraging = true;
const int kAveragingSamples = 5;
const int kSampleThreshold = 5;

//============================================funcoes do de wifi e mensagem ==========================================================
bool connectWiFi() {
  WiFi.mode(WIFI_STA);
  WiFi.begin(ssid, password);
  unsigned long start = millis();
  while (WiFi.status() != WL_CONNECTED && millis() - start < 10000) {
    delay(200);
  }
  return WiFi.status() == WL_CONNECTED;
}

void disconnectWiFi() {
  WiFi.disconnect(true);
  WiFi.mode(WIFI_OFF);
}

void sendMessage(String message) {
  String url = "https://api.callmebot.com/whatsapp.php?phone=" + phoneNumber +
               "&apikey=" + apiKey + "&text=" + urlEncode(message);

  WiFiClientSecure client;
  client.setInsecure();            // sem validar certificado (ok p/ projeto caseiro)
  HTTPClient http;
  http.begin(client, url);

  int httpResponseCode = http.GET();   // a API do CallMeBot usa GET
  if (httpResponseCode == 200) {
    Serial.println("Message sent successfully");
  } else {
    Serial.println("Error sending the message");
    Serial.print("HTTP response code: ");
    Serial.println(httpResponseCode);
  }
  http.end();
}
// Instâncias dos filtros
LowPassFilter low_pass_filter_red(kLowPassCutoff, kSamplingFrequency);
LowPassFilter low_pass_filter_ir(kLowPassCutoff, kSamplingFrequency);
HighPassFilter high_pass_filter(kHighPassCutoff, kSamplingFrequency);
Differentiator differentiator(kSamplingFrequency);
MovingAverageFilter<kAveragingSamples> averager_bpm;
MovingAverageFilter<kAveragingSamples> averager_r;
MovingAverageFilter<kAveragingSamples> averager_spo2;

// Estatísticas para a oximetria de pulso
MinMaxAvgStatistic stat_red;
MinMaxAvgStatistic stat_ir;

// Momento (ms) do último batimento
long last_heartbeat = 0;
//============================================================== checa se esta anormal =======================================================================
void checkAlert(int bpm, float spo2) {
    if (millis() < kStartupDelayMs) {
    abnormalCount = 0;
    return;
  }
  String reason = "";
  if (bpm > kBpmMax) reason += "BPM alto: " + String(bpm) + ". ";
  if (bpm < kBpmMin) reason += "BPM baixo: " + String(bpm) + ". ";
  if (spo2 < kSpo2Min) reason += "SpO2 baixo: " + String(spo2, 1) + "%. ";

  if (reason == "") {
    abnormalCount = 0;
    return;
  }

  abnormalCount++;
  if (abnormalCount < kAlertConsecutive) return;
  if (lastAlert != 0 && millis() - lastAlert < kAlertCooldownMs) return;

  Serial.println("Anormalidade detectada, conectando ao WiFi...");
  if (connectWiFi()) {
    sendMessage("ALERTA do monitor: " + reason);
    lastAlert = millis();
    abnormalCount = 0;
  } else {
    Serial.println("Falha ao conectar no WiFi");
  }
  disconnectWiFi();

  // A conexão bloqueia por alguns segundos e o sensor fica sem leitura:
  // reinicia a medição para não usar dados quebrados
  differentiator.reset();
  averager_bpm.reset();
  averager_r.reset();
  averager_spo2.reset();
  low_pass_filter_red.reset();
  low_pass_filter_ir.reset();
  high_pass_filter.reset();
  stat_red.reset();
  stat_ir.reset();
  last_heartbeat = 0;
}

//================================================================setup =================================================================
void setup() {
  Serial.begin(9600);
  Wire.begin(SDA, SCL);

  if(sensor.begin() && sensor.setSamplingRate(kSamplingRate)) { 
    Serial.println("Sensor iniciando...");
  }
  else {
    Serial.println("Sensor não achado");  

  }
}



// Fatores de calibração para converter o valor R em SpO2
// Veja https://www.maximintegrated.com/en/design/technical-documents/app-notes/6/6845.html
float kSpO2_A = 1.5958422;
float kSpO2_B = -34.6596622;
float kSpO2_C = 112.6898759;

/**Momento (ms) do último batimento
long last_heartbeat = 0;
*/
// Momento (ms) usado na detecção do dedo
long finger_timestamp = 0;
bool finger_detected = false;

// Última derivada, para detectar a passagem por zero
float last_diff = NAN;
bool crossed = false;
long crossed_time = 0;

//====================================================================== loop ===================================================================================
void loop() {
  auto sample = sensor.readSample(1000);
  float current_value_red = sample.red;
  float current_value_ir = sample.ir;
  
  // Detecta o dedo usando o valor bruto do sensor
  if(sample.red > kFingerThreshold) {
    if(millis() - finger_timestamp > kFingerCooldownMs) {
      finger_detected = true;
    }
  }
  else {
    // Zera os valores se o dedo for retirado
    differentiator.reset();
    averager_bpm.reset();
    averager_r.reset();
    averager_spo2.reset();
    low_pass_filter_red.reset();
    low_pass_filter_ir.reset();
    high_pass_filter.reset();
    stat_red.reset();
    stat_ir.reset();
    
    finger_detected = false;
    finger_timestamp = millis();
  }

  if(finger_detected) {
    current_value_red = low_pass_filter_red.process(current_value_red);
    current_value_ir = low_pass_filter_ir.process(current_value_ir);

    // Estatísticas para a oximetria de pulso
    stat_red.process(current_value_red);
    stat_ir.process(current_value_ir);

    // Detecção de batimento usando o valor do LED vermelho
    float current_value = high_pass_filter.process(current_value_red);
    float current_diff = differentiator.process(current_value);

    // Valores válidos?
    if(!isnan(current_diff) && !isnan(last_diff)) {
      
      // Detecta batimento - passagem por zero
      if(last_diff > 0 && current_diff < 0) {
        crossed = true;
        crossed_time = millis();
      }
      
      if(current_diff > 0) {
        crossed = false;
      }
  
      // Detecta batimento - limiar da borda de descida
      if(crossed && current_diff < kEdgeThreshold) {
        if(last_heartbeat != 0 && crossed_time - last_heartbeat > 450) {
          // Mostra os resultados
          int bpm = 60000/(crossed_time - last_heartbeat);
          float rred = (stat_red.maximum()-stat_red.minimum())/stat_red.average();
          float rir = (stat_ir.maximum()-stat_ir.minimum())/stat_ir.average();
          float r = rred/rir;
          float spo2 = kSpO2_A * r * r + kSpO2_B * r + kSpO2_C;
          spo2 = constrain(spo2, 0, 100); 

          if(bpm > 50 && bpm < 250) {
            // Fazer média?
            if(kEnableAveraging) {
              int average_bpm = averager_bpm.process(bpm);
              float average_r = averager_r.process(r);
              float average_spo2 = averager_spo2.process(spo2);
  
              // Mostra só se já tiver amostras suficientes
              if(averager_bpm.count() >= kSampleThreshold) {
                Serial.print("Time (ms): ");
                Serial.println(millis()); 
                Serial.print("Heart Rate (avg, bpm): ");
                Serial.println(average_bpm);
                Serial.print("R-Value (avg): ");
                Serial.println(average_r);  
                Serial.print("SpO2 (avg, %): ");
                Serial.println(average_spo2);  
                
                checkAlert(average_bpm, average_spo2);
              }
            }
           
          }

          // Zera as estatísticas
          stat_red.reset();
          stat_ir.reset();
        }
  
        crossed = false;
        last_heartbeat = crossed_time;
      }
    }

    last_diff = current_diff;
  } 
}