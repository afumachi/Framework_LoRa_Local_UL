/*
  MoT LoRa Uplink | WissTek IoT
  Última versão: Branquinho / Anderson / Filipe
  Hardware: PKLoRa ESP32 ou PKLoRa NodeMCU ou 
  Nó Sensor - 
*/

//=======================================================================
// 1 - Escolha do Módulo - ESP32 ou NodeMCU
//=======================================================================

// Remova o comentário da linha referente ao módulo que você está utilizando e comente a outro

#define PKLORA_ESP32 // HARDWARE COM ESP32 + RFM95W do Wisstek IoT

//#define PKLORA_NODEMCU // HARDWARE COM ESP12E - NODEMCU + RFM95W do Wisstek IoT

//#define JVTECH_ESP32   // HARDWARE COM ESP32 +  Rádio SX1276 da JVTECH
// https://jvtech.lojaintegrada.com.br/placa-base-modulo-iot-jvtech


//=======================================================================
// 2 - Biblioteca - chama o arquivo Biblioteca.h
//=======================================================================

// Bibliotecas comuns para os Hardwares ESP32 e NodeMCU

#include <SPI.h>  // A SPI é usada para conectar o Módulo de Processamento ao RFM95
#include <LoRa.h> // Biblioteca do Módulo de Rádio LoRa RFM95W
// Para ESP32
#include <Arduino.h> // Biblioteca nativa do ESP32

//=======================================================================
// 3 - Configuração de Setup de Rádio LoRa
//=======================================================================

// ============= CAMADA FÍSICA
// Parâmetros do LoRa
#define FREQUENCY_IN_HZ            903E6    // LoRa Frequency
#define txPower                    20       // TX power in dBm, defaults to 17
#define spreadingFactorSetup       7       // ranges from 6-12,default 7
#define signalBandwidthSetup       500E3    // signal bandwidth in Hz
#define codingRateDenominatorSetup 5        // denominator of the coding rate

// Habilita ou disabilita o uso CRC, por padrão o CRC não é usado.
//#define loraCRC


//=======================================================================
// 4 - Mapeamento dos Pinos
//=======================================================================


#if defined(JVTECH_ESP32)
  // ============= Pinagem na placa da JVTECH da ligação do RFM95 com o ESP32
  #define SCK_PIN   18 // JVtech 18 // PKLoRa 5
  #define MISO_PIN  19
  #define MOSI_PIN  23 // JVtech 23 // PKLoRa 27
  #define NSS_PIN   5  // JVtech 5  // PKLoRa 18
  #define RST_PIN   14
  #define DIO0_PIN  26
  #define DIO1_PIN  13 // JVtech 13 // PKLoRa 35

  // ============= CAMADA DE APLICAÇÃO
  // Pinos dos LEDs  
  #define PIN_RGB 2 // GPIO02 conforme o diagrama

#elif defined(PKLORA_ESP32)
  // ============= Pinagem na placa da PK-LoRa da ligação do RFM95 com o ESP32
  #define SCK_PIN   5
  #define MISO_PIN  19
  #define MOSI_PIN  27
  #define NSS_PIN   18
  #define RST_PIN   14
  #define DIO0_PIN  26
  #define DIO1_PIN  35
  #define DIO2_PIN  34

  // ============= CAMADA DE APLICAÇÃO
  // ESP32 I/Os - DIAGRAMA DE PINOS ENTRADAS E SAÍDAS
  // Pinos de Saída Digitais (Opcional, mas útil para debug no Gateway)
  #define LED_VERMELHO_PIN  15
  #define LED_VERDE_PIN     4
  #define LED_AMARELO_PIN   2
  #define BOTAO_PIN         39

  #define LDR_PIN 36   // ADC1_CH0 — sensor LDR - PIN VP

#elif defined(PKLORA_NODEMCU)
  // ============= Pinagem na placa da PK-LoRa da ligação do RFM95 com o Node-MCU
  #define SCK_PIN   14    // PIN D5
  #define MISO_PIN  12    // PIN D6
  #define MOSI_PIN  13    // PIN D7
  #define NSS_PIN   15    // PIN D8
  #define RST_PIN   0     // PIN D3
  #define DIO0_PIN  5     // PIN D1

  // ============= CAMADA DE APLICAÇÃO
  // Pinos dos LEDs
  #define LED_VERMELHO_PIN  2    // PINO D4
  #define LED_VERDE_PIN     4    // PINO D2
  #define LDR_PIN A0   // ADC1_CH0 — sensor LDR - PIN VP

#else
  #error "Por favor, definir a placa de hardware  (PKLORA_ESP32 ou JVTECH_ESP32 ou PKLORA_NODEMCU) no topo deste código!"
#endif


// Váriáveis utilizadas no código
int RSSI_dBm_DL; // Variável com a potência rádio recebida (RSSI) em dBm
int RSSI_DL;     // Variável de mapeamento da RSSI em um valor de 0 a 255 para colocar no pacote

float SNR_DL_bruto;   // Variável com a relação sinal ruído
uint8_t SNR_DL;           // Variável inteira para enviar a SNR, que será convertida para a SNR original no Python

// ============== CAMADA MAC

#define TAMANHO_PACOTE 20

byte PacoteDL[TAMANHO_PACOTE];
byte PacoteUL[TAMANHO_PACOTE];

bool lss_mode = 0;
bool uplink_mode = 0;
unsigned long tempo_radio = 200UL;                     // Tempo recebido em DL[6] (em ms ou unidade definida pelo protocolo)

// Variável global para armazenar o tempo da última execução
unsigned long ultimoTempo = 0; 
// Intervalo de tempo desejado em milissegundos
const long intervalo = 200;

// ============= CAMADA DE REDE
// Identificação do sensor e tamanho de pacote
int ID_sensor = 1; // Variável de iIdentificação do sensor que está no pacote de DL byte 8
int ID_gateway = 0;    // Variável com o ID_gateway que estará no pacote de DL byte 10

// ============== CAMADA DE TRANSPORTE
uint16_t contadorUL = 0;
uint16_t contadorDL = 0;
uint16_t medidasLSS = 0;

int luminosidade; // Variável que vai receber o valor da luminosidade entre 0 e 4095 - ADC 12 bits
uint8_t feedback_led_amarelo = 0;
bool primeiro_setup = 1;
bool primeiro_pacote_DL = 0;
//=======================================================================
// 5 - Setup de inicialização
//=======================================================================
// Inicializa as camadas
void setup() {

  Serial.begin(115200);
  delay(20);

  #if defined(PKLORA_ESP32) || defined(PKLORA_NODEMCU)
    // --- Inicialização de I/O ---
    pinMode(LED_VERMELHO_PIN, OUTPUT);
    pinMode(LED_VERDE_PIN, OUTPUT);
    pinMode(LDR_PIN, INPUT);

  #endif

  #if defined(PKLORA_ESP32)
    pinMode(BOTAO_PIN, INPUT); 
    pinMode(LED_AMARELO_PIN, OUTPUT);
    // Configuração ADC para o LDR
    analogReadResolution(12);
    analogSetAttenuation(ADC_11db);
  #endif

  #if defined(PKLORA_ESP32) || defined(PKLORA_NODEMCU)
    // Garante que os LEDs iniciem desligados
    digitalWrite(LED_VERMELHO_PIN, LOW);
    digitalWrite(LED_VERDE_PIN, LOW);
  #endif

  #if defined(PKLORA_ESP32)
    digitalWrite(LED_AMARELO_PIN, LOW);
  #endif

  // --- Inicialização Módulo RF95 (LoRa) ---
  #if defined(PKLORA_ESP32) || defined(JVTECH_ESP32)
    // 1. Remapeia e inicializa o barramento SPI com os pinos do seu Kit
    SPI.begin(SCK_PIN, MISO_PIN, MOSI_PIN, NSS_PIN);
  #endif
  
  // 2. Informa à biblioteca LoRa os pinos de controle
  LoRa.setPins(NSS_PIN, RST_PIN, DIO0_PIN);

  if (!LoRa.begin(FREQUENCY_IN_HZ)) {
    Serial.println("Erro ao iniciar módulo RFM95");
  }
 
  Serial.println("LoRa Inicializado com Sucesso!");

  #ifdef loraCRC   // Habilitação do CRC do chip lora  (Configurado em bibliotecas.h)
    LoRa.enableCrc();
  #endif

  #if defined(PKLORA_ESP32) || defined(PKLORA_NODEMCU)
    // Pisca o LED Verde para indicar inicialização bem-sucedida
    digitalWrite(LED_VERDE_PIN, HIGH);
    delay(2000);
    digitalWrite(LED_VERDE_PIN, LOW);
  #endif

  #if defined(JVTECH_ESP32)
    // Acende em VERDE (Pino, Vermelho, Verde, Azul de 0 a 255)
    neopixelWrite(PIN_RGB, 0, 255, 0);
    delay(2000);
    neopixelWrite(PIN_RGB, 0, 0, 0);
  #endif  

} // FIM DO SETUP

//=======================================================================
//  5 - Loop de repetição
//=======================================================================
// A função loop irá executar repetidamente
void loop() {

  if (uplink_mode == 0){
    Phy_radio_receive_DL(); // Função que recebe os pacotes pelo rádio
  }
  else if(uplink_mode == 1){// era somente if aaf 09/11
    
    unsigned long tempoAtual = millis(); // estava fora, antes do if aaf 09/11

    // Verifica se a diferença entre o tempo atual e a última execução é de 500ms ou mais
    if (tempoAtual - ultimoTempo >= intervalo) {
      // Salva o tempo atual como o tempo da última execução
      ultimoTempo = tempoAtual;

      // Chama a sua função
      App_radio_send_UL();
    }
  }

}

