
void Phy_radio_receive_DL() {

  // Parâmetros do LoRa caso primeira energização do módulo NodeMCU/ESP32
  if (primeiro_setup == 1){
    //Serial.println("Primeiro SETUP");
    LoRa.sleep();

    LoRa.setSpreadingFactor(spreadingFactorSetup);
    LoRa.setSignalBandwidth(signalBandwidthSetup);
    LoRa.setCodingRate4(codingRateDenominatorSetup);
    LoRa.setTxPower(txPower);

    LoRa.idle(); // Retorna ao modo standby-recepção
      uplink_mode = 0;
      contadorUL = 0;
      contadorDL = 0;
      medidasLSS = 0;
      primeiro_setup = 0;
      primeiro_pacote_DL = 0;
  }

  // Neste ponto zeramos o pacote de DL para garantir que ele não está carregando nenhuma informação de comunicação anterior.
  for (int i = 0; i < TAMANHO_PACOTE; i++) {
    PacoteDL[i] = 0;    
  }
  
  // Escuta o Rádio LoRa se identificou algum preâmbulo de Pacote
  uint8_t packetSize = LoRa.parsePacket();

  // Caso positivo, identifica o tamanho do Payload do Pacote
  if (packetSize) {
    #if defined(PKLORA_ESP32) || defined(PKLORA_NODEMCU)
      digitalWrite(LED_VERDE_PIN, HIGH); // Liga Led Verde Indicando Inicio da leitura do Pacote
    #endif
    #if defined(JVTECH_ESP32)
      // Acende em VERDE (Pino, Vermelho, Verde, Azul de 0 a 255)
      neopixelWrite(PIN_RGB, 0, 255, 0);
    #endif
    //Serial.println("Pacote DL IDENTIFICADO");
    // Realiza a leitura caso Payload do Pacote seja compatível com o Pacote de 6 Bytes
    if (packetSize >= TAMANHO_PACOTE) {

      for (int i = 0; i < TAMANHO_PACOTE; i++) {
        PacoteDL[i] = LoRa.read();  // Aloca no Pacote de DL os 6 bytes que vieram do RFM95
      }

      // ADICIONADO Variáveis de recebimento do valores de rádio LoRa
      RSSI_dBm_DL = LoRa.packetRssi();
      SNR_DL_bruto = LoRa.packetSnr();

      #if defined(PKLORA_ESP32) || defined(PKLORA_NODEMCU)
        digitalWrite(LED_VERDE_PIN, LOW); // Fim da leitura do Pacote
      #endif
      #if defined(JVTECH_ESP32)
        // Apaga o VERDE (Pino, Vermelho, Verde, Azul de 0 a 255)
        neopixelWrite(PIN_RGB, 0, 0, 0);
      #endif      
      // Caso Pacote direcionado a este sensor, chama função MAC
      Mac_radio_receive_DL();

    }
  }
}  

//================ ENVIA O PACOTE UL ========
void Phy_radio_send_UL() {

  // Determina o offset baseado na frequência usada
  // (Ajuste para 164 se estiver usando 433MHz)
  int offset = 157; // Offset 157 para Frequência de 915MHz

  // Recupera o valor bruto (PacketRssi) para aplicar a nova fórmula
  int Rssi_DL_bruto = RSSI_dBm_DL + offset;

  if (SNR_DL_bruto >= 0) {
    // Sua fórmula com correção de linearidade (16/15)
    RSSI_dBm_DL = ((1.0666 * Rssi_DL_bruto) - offset); // 16/15 * RSSI - 157
  } else {
    // Fórmula para sinal abaixo do ruído (SNR < 0)
    RSSI_dBm_DL = ((Rssi_DL_bruto - offset) + (SNR_DL_bruto));
  }  
  
  //--- Bloco que faz adequação da leitura de RSSI para um byte ---

  if(RSSI_dBm_DL > -10.5)  // Caso a RSSI medida esteja acima do valor superior -10,5 dBm
  {
   RSSI_DL = 127; // equivalente a -10,5 dBm 
  }

  if(RSSI_dBm_DL <= -10.5 && RSSI_dBm_DL >= -74) // Caso a RSSI medida esteja no intervalo [-10,5 dBm e -74 dBm]
  {
   RSSI_DL = ((RSSI_dBm_DL +74)*2) ;
  }

  if(RSSI_dBm_DL < -74) // Caso a RSSI medida esteja no intervalo ]-74 dBm e -138 dBm]
  {
   RSSI_DL = (((RSSI_dBm_DL +74)*2)+256) ;
  }

  // 1. Trava o valor entre -30 e +30 para evitar que o byte estoure
  if (SNR_DL_bruto < -30.0) SNR_DL_bruto = -30.0;
  if (SNR_DL_bruto > 30.0) SNR_DL_bruto = 30.0;

  // Usamos uint8_t (byte) para ocupar apenas 1 byte na memória.
  // Usamos a função round() para garantir que o número float seja 
  // arredondado corretamente antes de virar inteiro.
  SNR_DL = (uint8_t)round((SNR_DL_bruto + 30.0) * 4.0); // Offset de 30.0dB e passo de 0.25dB (* 4.0)

  // =================Informações de gerência do pacote Início da montagem do pacote de UL
  PacoteUL[0] = RSSI_DL;
  PacoteUL[1] = SNR_DL;
  
  #if defined(PKLORA_ESP32) || defined(PKLORA_NODEMCU)
    // Pisca o LED de transmissão de pacote UL
    digitalWrite(LED_VERMELHO_PIN, HIGH); // Início da Transmissão
  #endif

  #if defined(JVTECH_ESP32)
    // Liga o VERMELHO (Pino, Vermelho, Verde, Azul de 0 a 255)
    neopixelWrite(PIN_RGB, 255, 0, 0);
  #endif 

  LoRa.beginPacket();                 // Inicia o envio do pacote ao rádio
  
  for (int i = 0; i < TAMANHO_PACOTE; i++) {
    LoRa.write(PacoteUL[i]);          // Envia byte a byte as informações para o Rádio
  }
  LoRa.endPacket();                   // Finaliza o envio do pacote
  LoRa.idle();  // Retorna ao modo standby/recepção
  
  #if defined(PKLORA_ESP32) || defined(PKLORA_NODEMCU)
    digitalWrite(LED_VERMELHO_PIN, LOW); // Fim da Transmissão
  #endif
  #if defined(JVTECH_ESP32)
    // Apaga o VERMELHO (Pino, Vermelho, Verde, Azul de 0 a 255)
    neopixelWrite(PIN_RGB, 0, 0, 0);
  #endif  

}

