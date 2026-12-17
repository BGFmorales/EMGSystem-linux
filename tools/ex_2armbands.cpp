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

static_assert(N_EMG == Sensores::N_ADC, "N_EMG debe coincidir con Sensores::N_ADC");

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

// Espera `segundos` revisando g_run cada 100 ms (systemctl stop responde al instante).
static void esperar(double segundos) {
  auto fin = std::chrono::steady_clock::now() +
             std::chrono::milliseconds((int)(segundos * 1000));
  while (g_run && std::chrono::steady_clock::now() < fin)
    std::this_thread::sleep_for(std::chrono::milliseconds(100));
}

// Un hilo por Axon. Cada hilo tiene su propio Axon::Device, es decir su propio
// fd de /dev/i2c-N: sirve para configurar los sensores y para leer los 8 ADC.
// Los dos Axon usan las mismas direcciones, pero al ir en buses distintos no se
// pisan.
//
// Robustez: si el bus todavía no existe (al arrancar, /dev/i2c-N puede aparecer
// unos segundos tarde), si no responde ningún sensor, si salta una excepción o
// si todas las lecturas fallan durante 5 s, el hilo NO se rinde: espera y
// vuelve a inicializar el Axon. Así un Axon que tarda en estar listo empieza a
// transmitir en cuanto lo está, sin reiniciar el servicio.
static void axonWorker(AxonConfig cfg) {
  const double REINTENTO_S = 2.0;
  uint32_t counter = 0;     // se conserva entre reintentos: el puente ve un hueco,
                            // no un reinicio del contador
  int intento = 0;

  while (g_run) {
    int sock = -1;
    try {
      intento++;
      Axon::Device axon;
      if (!axon.iniciar(cfg.i2cBus)) {
        // Solo se registra el 1.º intento y luego cada 30, para no llenar el log.
        if (intento == 1 || intento % 30 == 0)
          fprintf(stderr, "[%s] no se pudo abrir i2c-%d (intento %d): reintentando cada %.0f s\n",
                  cfg.nombre, cfg.i2cBus, intento, REINTENTO_S);
        esperar(REINTENTO_S);
        continue;
      }

      // 1) Configuración de los sensores de ESTE Axon (LEDs y potenciómetro)
      axon.buscar();
      int presentes = 0;
      for (uint8_t id = 0; id < Sensores::N_IDS; id++) {
        if (axon.estaPresente(id)) {
          presentes++;
          axon.setLedColor(id, 0, id * 10, 255);
          axon.setLedOn(id, true);
        }
      }
      if (presentes == 0) {
        if (intento == 1 || intento % 30 == 0)
          fprintf(stderr, "[%s] i2c-%d abierto pero sin sensores (intento %d): reintentando\n",
                  cfg.nombre, cfg.i2cBus, intento);
        esperar(REINTENTO_S);
        continue;
      }
      axon.setPotTodosPorcentaje(10);
      if (intento > 1)
        printf("[%s] listo tras %d intentos (%d sensores)\n", cfg.nombre, intento, presentes);
      intento = 0;

      // 2) Socket propio y destino propio
      sock = socket(AF_INET, SOCK_DGRAM, 0);
      if (sock < 0) {
        perror("Error al crear socket UDP");
        esperar(REINTENTO_S);
        continue;
      }
      sockaddr_in server_addr{};
      server_addr.sin_family = AF_INET;
      server_addr.sin_port = htons(cfg.udpPort);
      inet_pton(AF_INET, UDP_IP, &server_addr.sin_addr);

      WindowPacket pkt;
      std::memset(&pkt, 0, sizeof(pkt));
      uint32_t sent = 0, failed = 0;
      uint32_t lecturas = 0, lecturasMalas = 0;   // para detectar un Axon caído
      int canales[N_EMG];

      const auto period = std::chrono::microseconds(1000000 / SR);
      auto next = std::chrono::steady_clock::now();
      auto lastStats = next;
      bool reiniciar = false;

      printf("[%s] i2c-%d -> %s:%d | %d canales, %d Hz, %d muestras/paquete (%zu bytes)\n",
             cfg.nombre, cfg.i2cBus, UDP_IP, cfg.udpPort, N_EMG, SR, N_WIN, sizeof(WindowPacket));
      fflush(stdout);

      while (g_run && !reiniciar) {
        for (int s = 0; s < N_WIN && g_run; s++) {
          // 3) Lectura de los 8 ADC por el bus de este Axon (-1 si alguno falla)
          axon.leerADCs(canales);
          bool todoMal = true;
          for (int j = 0; j < N_EMG; j++) {
            if (canales[j] != -1) todoMal = false;
#if USE_INT16
            pkt.data[s * N_EMG + j] = (int16_t)canales[j];   // ADC: 0..1023, o -1
#else
            pkt.data[s * N_EMG + j] = (float)canales[j];
#endif
          }
          lecturas++;
          if (todoMal) lecturasMalas++;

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
          printf("[%s] [stats] enviados=%u fallos=%u errores_adc=%u\n",
                 cfg.nombre, sent, failed, axon.erroresADC(true));
          fflush(stdout);
          // 5 s con TODAS las lecturas fallidas: el Axon se cayó (cable, bus).
          if (lecturas > 0 && lecturasMalas == lecturas) {
            fprintf(stderr, "[%s] todas las lecturas fallan desde hace 5 s: reinicializando i2c-%d\n",
                    cfg.nombre, cfg.i2cBus);
            reiniciar = true;
          }
          sent = failed = 0;
          lecturas = lecturasMalas = 0;
        }
      }
    }
    catch (const std::exception& e) {
      fprintf(stderr, "[%s] Error: %s (reintentando en %.0f s)\n",
              cfg.nombre, e.what(), REINTENTO_S);
    }
    if (sock >= 0) close(sock);
    if (g_run) esperar(REINTENTO_S);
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