 #include <SPI.h>
    #include <LoRa.h>

    #define LORA_NSS    10
    #define LORA_RST     9
    #define LORA_DIO0    2
    #define FREQUENCY    433E6
    #define BANDWIDTH    125E3
    #define SPREAD_FACTOR 7

    void setup() {
      Serial.begin(115200);
      while (!Serial && millis() < 3000);

      Serial.println("\n=======================================================");
      Serial.println("  ASTROSAT GROUND STATION - RECEIVER (STM32 NUCLEO)");
      Serial.println("=======================================================");

      LoRa.setPins(LORA_NSS, LORA_RST, LORA_DIO0);

      if (!LoRa.begin(FREQUENCY)) {
        Serial.println("[FAIL] LoRa init failed! Check wiring.");
        while (1);
      }

      LoRa.setSpreadingFactor(SPREAD_FACTOR);
      LoRa.setSignalBandwidth(BANDWIDTH);
      LoRa.enableCrc();

      Serial.println("[OK] LoRa initialized at 433 MHz");
      Serial.println("  Listening for incoming AstroSat packets...\n");
    }

    uint16_t calcAX25_FCS(uint8_t *data, uint16_t len) {
      uint16_t crc = 0xFFFF;
      for (uint16_t i = 0; i < len; i++) {
        crc ^= data[i];
        for (uint8_t bit = 0; bit < 8; bit++) {
          if (crc & 0x0001) crc = (crc >> 1) ^ 0x8408;
          else crc >>= 1;
        }
      }
      return crc ^ 0xFFFF;
    }

    void decodeCallsign(uint8_t *raw, char *out) {
      for (int i = 0; i < 6; i++) {
        out[i] = raw[i] >> 1;
      }
      out[6] = '\0';
    }

    void parsePacket(uint8_t *buf, int len) {
      Serial.println("==========================================================");

      if (len < 18) {
        Serial.println("[ERROR] Packet too short.");
        return;
      }

      if (buf[0] != 0x7E || buf[len - 1] != 0x7E) {
        Serial.println("[ERROR] Missing AX.25 0x7E flags.");
        return;
      }

      uint8_t *frameBody = buf + 1;
      uint16_t frameBodyLen = len - 3;

      uint16_t receivedFCS = buf[len - 3] | (buf[len - 2] << 8);
      uint16_t calculatedFCS = calcAX25_FCS(frameBody, frameBodyLen);

      if (receivedFCS != calculatedFCS) {
        Serial.println("[ERROR] FCS Checksum mismatch - packet corrupted!");
        return;
      }
      Serial.println("[OK] FCS Valid");

      char destCall[7];
      char srcCall[7];
      decodeCallsign(frameBody, destCall);
      decodeCallsign(frameBody + 7, srcCall);

      Serial.print("[ROUTING]  From: "); Serial.print(srcCall);
      Serial.print(" -> To: "); Serial.println(destCall);

      int headerOffset = 16 + 6 + 5;
      int payloadLen = frameBodyLen - headerOffset;

      if (payloadLen > 0) {
        char payloadStr[100];
        memcpy(payloadStr, frameBody + headerOffset, payloadLen);
        payloadStr[payloadLen] = '\0';

        Serial.print("[DATA]     ");
        Serial.println(payloadStr);
      } else {
        Serial.println("[DATA]     Empty Payload");
      }

      Serial.println("==========================================================\n");
    }

    void loop() {
      int packetSize = LoRa.parsePacket();

      if (packetSize > 0) {
        uint8_t buf[256];
        int len = 0;
        while (LoRa.available() && len < 256) {
          buf[len++] = LoRa.read();
        }

        Serial.print("\n[INCOMING] Packet Received! RSSI: ");
        Serial.print(LoRa.packetRssi());
        Serial.print(" dBm, SNR: ");
        Serial.print(LoRa.packetSnr());
        Serial.println(" dB");

        parsePacket(buf, len);
      }
    }