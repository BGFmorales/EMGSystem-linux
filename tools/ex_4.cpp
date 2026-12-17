#include "../lib/EMGSystem.h"
#include "../lib/AxonControl.h"

#include <chrono>
#include <thread>
#include <cstring>
#include <cstdint>
#include <iostream>
#include <unistd.h>
#include <sys/socket.h>
#include <netinet/in.h>
#include <arpa/inet.h>

#define SR 500
#define N_EMG 8
#define N_WIN 40          // muestras por paquete (igual que el firmware: 80 ms, 648 bytes)
#define USE_INT16 1       // 0 = formato float32 original

// IP/puerto del puente. El puerto debe coincidir con un dispositivo en
// /etc/synaptic-bridge/bridge_config.json (el ESP32 usaba 50032).
const char* UDP_IP   = "127.0.0.2";
const int   UDP_PORT = 50043;

#if USE_INT16
typedef int16_t sample_t;
constexpr uint16_t FLAG_INT16 = 0x8000;   // bit 15 de nChannels: muestras int16
#else
typedef float sample_t;
constexpr uint16_t FLAG_INT16 = 0x0000;
#endif

// Mismo layout que WindowHeader / WindowPacket del firmware (little-endian).
struct __attribute__((packed)) WindowHeader {
  uint32_t counter;     // incrementa por ventana: el puente detecta pérdidas
  uint16_t nChannels;
  uint16_t nSamples;
};

struct __attribute__((packed)) WindowPacket {
  WindowHeader hdr;
  sample_t data[N_WIN * N_EMG];           // [muestra][canal]
};
static_assert(sizeof(WindowHeader) == 8, "Header debe ser de 8 bytes");
static_assert(sizeof(WindowPacket) <= 1472, "paquete > 1472 bytes: baja N_WIN");

int main() {
  std::cout << "Iniciando sistema EMG en Luckfox..." << std::endl;
  
  Sensores::iniciar(2);                 // antes que nada
  Sensores::buscar();                   // lista los sensores 0x20..0x28
  for (uint8_t id = 0; id < Sensores::N_IDS; id++) {
    if (Sensores::estaPresente(id)) {
      Sensores::setLedColor(id, 0, id * int(200/20), 255);
      Sensores::setLedOn(id, true);
    }
  }

  Sensores::setPotTodosPorcentaje(10);
  EMGSystem EMG[] = {
    EMGSystem(0x50),
    EMGSystem(0x51),
    EMGSystem(0x52),
    EMGSystem(0x54),
    EMGSystem(0x55),
    EMGSystem(0x56),
    EMGSystem(0x58),
    EMGSystem(0x59)
  };

  try {
    int sock = socket(AF_INET, SOCK_DGRAM, 0);
    if (sock < 0) {
      perror("Error al crear socket UDP");
      return 1;
    }

    sockaddr_in server_addr{};
    server_addr.sin_family = AF_INET;
    server_addr.sin_port = htons(UDP_PORT);
    inet_pton(AF_INET, UDP_IP, &server_addr.sin_addr);

    static WindowPacket pkt;
    uint32_t counter = 0;
    uint32_t sent = 0, failed = 0;

    const auto period = std::chrono::microseconds(1000000 / SR);
    auto next = std::chrono::steady_clock::now();
    auto lastStats = next;

    std::cout << "\n=== Enviando a " << UDP_IP << ":" << UDP_PORT << " | "
              << N_EMG << " canales, " << SR << " Hz, " << N_WIN
              << " muestras/paquete (" << sizeof(WindowPacket) << " bytes) ===" << std::endl;

    while (true) {
      for (int s = 0; s < N_WIN; s++) {
        for (int j = 0; j < N_EMG; j++) {
#if USE_INT16
          int32_t raw = (int32_t)EMG[j].sensorDataRead();   // ADC 12 bits: 0..4095
          if (raw < -32768) raw = -32768;
          if (raw >  32767) raw =  32767;
          pkt.data[s * N_EMG + j] = (int16_t)raw;
#else
          pkt.data[s * N_EMG + j] = (float)EMG[j].sensorDataRead();
#endif
        }

        next += period;
        auto now = std::chrono::steady_clock::now();
        if (now - next > period * 10) {
          next = now;                       // atraso enorme: no recuperar de golpe
        } else {
          std::this_thread::sleep_until(next);
        }
      }

      pkt.hdr.counter   = counter++;        // avanza aunque el envío falle
      pkt.hdr.nChannels = (uint16_t)(N_EMG | FLAG_INT16);
      pkt.hdr.nSamples  = (uint16_t)N_WIN;

      ssize_t r = sendto(sock, &pkt, sizeof(pkt), 0,
                         (sockaddr*)&server_addr, sizeof(server_addr));
      if (r == (ssize_t)sizeof(pkt)) sent++; else failed++;

      auto now = std::chrono::steady_clock::now();
      if (now - lastStats >= std::chrono::seconds(5)) {
        lastStats = now;
        std::cout << "[stats] enviados=" << sent << " fallos=" << failed << std::endl;
        sent = failed = 0;
      }
    }
    close(sock);
  }
  catch (const std::exception& e) {
    std::cerr << "Error: " << e.what() << std::endl;
    return -1;
  }
  return 0;
}
