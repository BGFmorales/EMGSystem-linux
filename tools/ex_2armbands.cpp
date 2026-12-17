#include "../lib/EMGSystem.h"
#include "../lib/AxonControl.h"

#include <atomic>
#include <chrono>
#include <csignal>
#include <cstdint>
#include <cstdio>
#include <cstring>
#include <iostream>
#include <thread>
#include <vector>
#include <unistd.h>
#include <sys/socket.h>
#include <netinet/in.h>
#include <arpa/inet.h>

#define SR 500
#define N_EMG 8
#define N_WIN 40          // muestras por paquete (igual que el firmware: 80 ms, 648 bytes)
#define USE_INT16 1       // 0 = formato float32 original

// IP del puente. Cada Axon sale por su propio puerto; ambos deben estar
// registrados como dispositivos en /etc/synaptic-bridge/bridge_config.json.
const char* UDP_IP = "127.0.0.2";

struct AxonConfig {
  const char* nombre;
  int i2cBus;      // /dev/i2c-N donde está conectado este Axon
  int udpPort;     // puerto UDP por el que se publica
};

static const AxonConfig AXONES[] = {
  { "Axon A", 4, 50043 },
  { "Axon B", 2, 50044 },
};

// Direcciones de los 8 ADC de cada Axon (son las mismas en los dos)
static const uint8_t ADC_ADDR[N_EMG] = { 0x50, 0x51, 0x52, 0x54, 0x55, 0x56, 0x58, 0x59 };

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

static std::atomic<bool> g_run(true);
static void onSignal(int) { g_run = false; }

// Un hilo por Axon: configura sus sensores, lee sus 8 canales a SR Hz y los envía.
static void axonWorker(AxonConfig cfg) {
  try {
    // 1) Control de sensores de ESTE Axon (LEDs y potenciómetro), solo al arrancar
    {
      Axon::Device ctl;
      if (ctl.iniciar(cfg.i2cBus)) {
        ctl.buscar();
        for (uint8_t id = 0; id < Sensores::N_IDS; id++) {
          if (ctl.estaPresente(id)) {
            ctl.setLedColor(id, 0, id * 10, 255);
            ctl.setLedOn(id, true);
          }
        }
        ctl.setPotTodosPorcentaje(10);
      } else {
        fprintf(stderr, "[%s] no se pudo abrir i2c-%d para configurar los sensores\n",
                cfg.nombre, cfg.i2cBus);
      }
    }

    // 2) Lectura de los 8 ADC de este Axon, en su bus
    const int b = cfg.i2cBus;
    EMGSystem EMG[N_EMG] = {
      EMGSystem(ADC_ADDR[0], b), EMGSystem(ADC_ADDR[1], b),
      EMGSystem(ADC_ADDR[2], b), EMGSystem(ADC_ADDR[3], b),
      EMGSystem(ADC_ADDR[4], b), EMGSystem(ADC_ADDR[5], b),
      EMGSystem(ADC_ADDR[6], b), EMGSystem(ADC_ADDR[7], b),
    };

    // 3) Socket propio y destino propio
    int sock = socket(AF_INET, SOCK_DGRAM, 0);
    if (sock < 0) {
      perror("Error al crear socket UDP");
      return;
    }
    sockaddr_in server_addr{};
    server_addr.sin_family = AF_INET;
    server_addr.sin_port = htons(cfg.udpPort);
    inet_pton(AF_INET, UDP_IP, &server_addr.sin_addr);

    WindowPacket pkt;
    uint32_t counter = 0;
    uint32_t sent = 0, failed = 0;

    const auto period = std::chrono::microseconds(1000000 / SR);
    auto next = std::chrono::steady_clock::now();
    auto lastStats = next;

    printf("[%s] i2c-%d -> %s:%d | %d canales, %d Hz, %d muestras/paquete (%zu bytes)\n",
           cfg.nombre, cfg.i2cBus, UDP_IP, cfg.udpPort, N_EMG, SR, N_WIN, sizeof(WindowPacket));

    while (g_run) {
      for (int s = 0; s < N_WIN && g_run; s++) {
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
      if (!g_run) break;

      pkt.hdr.counter   = counter++;        // avanza aunque el envío falle
      pkt.hdr.nChannels = (uint16_t)(N_EMG | FLAG_INT16);
      pkt.hdr.nSamples  = (uint16_t)N_WIN;

      ssize_t r = sendto(sock, &pkt, sizeof(pkt), 0,
                         (sockaddr*)&server_addr, sizeof(server_addr));
      if (r == (ssize_t)sizeof(pkt)) sent++; else failed++;

      auto now = std::chrono::steady_clock::now();
      if (now - lastStats >= std::chrono::seconds(5)) {
        lastStats = now;
        printf("[%s] [stats] enviados=%u fallos=%u\n", cfg.nombre, sent, failed);
        fflush(stdout);
        sent = failed = 0;
      }
    }
    close(sock);
  }
  catch (const std::exception& e) {
    fprintf(stderr, "[%s] Error: %s\n", cfg.nombre, e.what());
  }
}

int main() {
  std::signal(SIGINT, onSignal);
  std::signal(SIGTERM, onSignal);

  std::cout << "Iniciando sistema EMG en Luckfox (2 Axon)..." << std::endl;

  std::vector<std::thread> hilos;
  for (const AxonConfig& cfg : AXONES) hilos.emplace_back(axonWorker, cfg);
  for (std::thread& t : hilos) t.join();

  std::cout << "Terminado." << std::endl;
  return 0;
}
