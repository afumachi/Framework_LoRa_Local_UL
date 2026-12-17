//================ RECEBE O PACOTE DE DL DA CAMADA DE REDE ========
void Transp_radio_receive_DL() { 

  medidasLSS = (((int(PacoteDL[14]))*256) + (PacoteDL[15]));
  Serial.print("medidasLSS : ");
  Serial.println(medidasLSS);
  contadorDL = contadorDL + 1;
  if ((medidasLSS > 0) & (primeiro_pacote_DL == 1)){
    uplink_mode = 1;
    primeiro_pacote_DL = 0;
  } 

  App_radio_receive_DL();

}


//================ ENVIA O PACOTE DE UL À CAMADA DE REDE ========
void Transp_radio_send_UL() { 

  contadorUL = contadorUL + 1;  // Incrementa o contador de pacote de UL
  Serial.print("contadorUL : ");
  Serial.println(contadorUL);

  PacoteUL[12] = contadorDL/256; //PacoteDL[DL_COUNTER_MSB];
  PacoteUL[13] = contadorDL%256; //PacoteDL[DL_COUNTER_LSB];

  PacoteUL[14] = contadorUL/256; // = (contadorUL >> 8) & 0xFF; 
  PacoteUL[15] = contadorUL%256; // = contadorUL & 0xFF;

  if (uplink_mode == 1){
    if (contadorUL > medidasLSS){
      uplink_mode = 0;
      contadorUL = 0;
      contadorDL = 0;
      medidasLSS = 0;
      primeiro_setup = 1;
    }
  }
  
  Net_radio_send_UL();

}
