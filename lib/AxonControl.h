/*
  AxonControl.h  (versión Linux / Luckfox)
  ========================================
  Equivalente de AxonControl.h + TPL0102 + MCP4551 del ESP32, pero usando
  /dev/i2c-N en vez de Wire. Es header-only: basta con incluirlo.

  Contenido:
    Axon::I2CBus   acceso al bus (open / write / read / writeRead / probe)
    TPL0102        potenciómetro digital doble (misma API que en Arduino)
    MCP4551        potenciómetro digital (misma API que en Arduino)
    Axon::Device   control de los sensores de UN Axon (dirección = 0x20 + ID, ID 0-8)
    Sensores::     lo mismo para un solo Axon, sin crear objetos (usa un Device global)

  Uso:
    #include "../lib/AxonControl.h"

    // Un solo Axon:
    Sensores::iniciar(4);                  // abre /dev/i2c-4  (reemplaza a Wire.begin())
    Sensores::buscar();
    Sensores::setPotTodosPorcentaje(10);   // todos al 10 %
    Sensores::setPotPorcentaje(3, 50);     // sensor ID 3 al 50 %
    Sensores::setPot(5, 200);              // sensor ID 5 a 200 (crudo)

    // Dos Axon (mismas direcciones, un bus cada uno):
    Axon::Device axonA, axonB;
    axonA.iniciar(4);  axonB.iniciar(2);
    axonA.setPotTodosPorcentaje(10);  axonB.setLedColor(3, 255, 0, 0);

    // Leer los ADC EMG de cada Axon por su propio bus (fd persistente):
    int v = axonA.leerADC(0x50);           // -1 si falla
    int canales[Sensores::N_ADC];
    axonB.leerADCs(canales);               // los 8 de Sensores::ADC_ADDR

    TPL0102 pot(0x53);                     // usa el mismo bus abierto con iniciar()
    pot.begin();
    pot.setPercent(TPL0102::POT_A, 40);

  Notas:
    - La velocidad del bus (100/400 kHz) NO se cambia desde el código en Linux:
      se define en el device tree (clock-frequency del nodo &i2cX).
    - Compila con C++11 o superior. No requiere librerías extra.
*/
#pragma once

#include <cstdint>
#include <cstddef>
#include <cstdio>
#include <cstring>
#include <cmath>
#include <cerrno>
#include <fcntl.h>
#include <unistd.h>
#include <sys/ioctl.h>
#include <linux/i2c.h>
#include <linux/i2c-dev.h>

// ═══════════════════════════════════════════════════════════════════════
//  Bus I2C
// ═══════════════════════════════════════════════════════════════════════
namespace Axon {

class I2CBus {
 public:
  I2CBus() : fd_(-1), cur_(-1), err_(0) {}
  ~I2CBus() { close(); }
  I2CBus(const I2CBus&) = delete;
  I2CBus& operator=(const I2CBus&) = delete;

  bool open(int busNum) {
    char path[32];
    snprintf(path, sizeof(path), "/dev/i2c-%d", busNum);
    return open(path);
  }

  bool open(const char* path) {
    close();
    fd_ = ::open(path, O_RDWR);
    if (fd_ < 0) { err_ = errno; return false; }
    cur_ = -1;
    err_ = 0;
    return true;
  }

  void close() {
    if (fd_ >= 0) ::close(fd_);
    fd_ = -1;
    cur_ = -1;
  }

  bool isOpen() const { return fd_ >= 0; }

  // Envía los bytes en una sola transacción (equivale a beginTransmission/write/endTransmission)
  bool write(uint8_t addr, const uint8_t* data, size_t len) {
    if (!select(addr)) return false;
    ssize_t r = ::write(fd_, data, len);
    if (r == (ssize_t)len) { err_ = 0; return true; }
    err_ = (r < 0) ? errno : EIO;
    return false;
  }

  // Lee len bytes (equivale a requestFrom)
  bool read(uint8_t addr, uint8_t* data, size_t len) {
    if (!select(addr)) return false;
    ssize_t r = ::read(fd_, data, len);
    if (r == (ssize_t)len) { err_ = 0; return true; }
    err_ = (r < 0) ? errno : EIO;
    return false;
  }

  // Escribe y luego lee con "repeated start" (equivale a endTransmission(false) + requestFrom)
  bool writeRead(uint8_t addr, const uint8_t* wdata, size_t wlen,
                 uint8_t* rdata, size_t rlen) {
    if (fd_ < 0) { err_ = EBADF; return false; }
    struct i2c_msg msgs[2];
    std::memset(msgs, 0, sizeof(msgs));
    msgs[0].addr  = addr;
    msgs[0].flags = 0;
    msgs[0].len   = (uint16_t)wlen;
    msgs[0].buf   = const_cast<uint8_t*>(wdata);
    msgs[1].addr  = addr;
    msgs[1].flags = I2C_M_RD;
    msgs[1].len   = (uint16_t)rlen;
    msgs[1].buf   = rdata;
    struct i2c_rdwr_ioctl_data d;
    d.msgs  = msgs;
    d.nmsgs = 2;
    if (ioctl(fd_, I2C_RDWR, &d) < 0) { err_ = errno; return false; }
    err_ = 0;
    return true;
  }

  // Lee len bytes de addr en UNA sola ioctl (I2C_RDWR), sin tocar la dirección
  // seleccionada con I2C_SLAVE. Es lo más rápido cuando se alternan muchas
  // direcciones en cada muestra (los 8 ADC EMG): no hay open/close ni select.
  bool readFrom(uint8_t addr, uint8_t* data, size_t len) {
    if (fd_ < 0) { err_ = EBADF; return false; }
    struct i2c_msg msg;
    std::memset(&msg, 0, sizeof(msg));
    msg.addr  = addr;
    msg.flags = I2C_M_RD;
    msg.len   = (uint16_t)len;
    msg.buf   = data;
    struct i2c_rdwr_ioctl_data d;
    d.msgs  = &msg;
    d.nmsgs = 1;
    if (ioctl(fd_, I2C_RDWR, &d) < 0) { err_ = errno; return false; }
    err_ = 0;
    return true;
  }

  // ¿Hay algún dispositivo que responda en esa dirección? (como i2cdetect)
  bool probe(uint8_t addr) {
    if (!select(addr)) return false;
    struct i2c_smbus_ioctl_data args;
    args.read_write = I2C_SMBUS_WRITE;
    args.command    = 0;
    args.size       = I2C_SMBUS_QUICK;
    args.data       = nullptr;
    if (ioctl(fd_, I2C_SMBUS, &args) >= 0) { err_ = 0; return true; }
    if (errno == ENXIO || errno == EREMOTEIO) { err_ = errno; return false; }
    // El controlador no soporta "quick write": probar leyendo un byte
    uint8_t b;
    if (::read(fd_, &b, 1) == 1) { err_ = 0; return true; }
    err_ = errno;
    return false;
  }

  int lastErrno() const { return err_; }

  // Código de error estilo Arduino (endTransmission): 0 ok, 2 NACK, 4 otro, 5 timeout
  uint8_t errorCode() const {
    switch (err_) {
      case 0:         return 0;
      case ENXIO:
      case EREMOTEIO: return 2;
      case ETIMEDOUT: return 5;
      default:        return 4;
    }
  }

 private:
  bool select(uint8_t addr) {
    if (fd_ < 0) { err_ = EBADF; return false; }
    if (cur_ == addr) return true;
    if (ioctl(fd_, I2C_SLAVE, addr) < 0) {
      // EBUSY: un driver del kernel ya usa esa dirección; forzar el acceso
      if (errno != EBUSY || ioctl(fd_, I2C_SLAVE_FORCE, addr) < 0) {
        err_ = errno;
        return false;
      }
    }
    cur_ = addr;
    return true;
  }

  int fd_;
  int cur_;   // dirección esclava seleccionada actualmente (-1 = ninguna)
  int err_;
};

// Bus compartido por toda la biblioteca (se abre con Sensores::iniciar o bus().open)
inline I2CBus& bus() {
  static I2CBus b;
  return b;
}

inline void delay_ms(unsigned ms) { usleep(ms * 1000u); }

}  // namespace Axon

// ═══════════════════════════════════════════════════════════════════════
//  TPL0102 — potenciómetro digital doble (100 kΩ, 256 pasos)
// ═══════════════════════════════════════════════════════════════════════
class TPL0102 {
 public:
  enum : uint8_t { POT_A = 0, POT_B = 1 };

  explicit TPL0102(uint8_t address = 0x53, Axon::I2CBus& b = Axon::bus())
      : bus_(b), address_(address), nominal_(100000.0f) {
    wiper_[0] = wiper_[1] = 0;
  }

  // Equivale a begin(): configura el ACR y lee las posiciones iniciales
  bool begin() {
    if (!writeRegister(REG_ACR, 0xC0)) return false;   // modo volátil, sin shutdown
    Axon::delay_ms(10);
    updateWiperCache(POT_A);
    updateWiperCache(POT_B);
    return true;
  }
  // Compatibilidad con begin(i2cSpeed): en Linux la velocidad la fija el device tree
  bool begin(uint32_t /*i2cSpeed*/) { return begin(); }

  bool setWiper(uint8_t channel, uint8_t value) {
    if (channel > 1) return false;
    if (writeRegister(channel == POT_A ? REG_WRA : REG_WRB, value)) {
      wiper_[channel] = value;
      return true;
    }
    return false;
  }

  uint8_t getWiper(uint8_t channel) const { return channel > 1 ? 0 : wiper_[channel]; }

  bool setPercent(uint8_t channel, float percent) {
    if (percent < 0.0f)   percent = 0.0f;
    if (percent > 100.0f) percent = 100.0f;
    return setWiper(channel, (uint8_t)((percent / 100.0f) * 255));
  }

  bool setResistance(uint8_t channel, float resistance) {
    if (resistance < 0.0f)     resistance = 0.0f;
    if (resistance > nominal_) resistance = nominal_;
    return setWiper(channel, (uint8_t)((resistance / nominal_) * 255));
  }

  float getResistance(uint8_t channel) const {
    if (channel > 1) return 0.0f;
    return (wiper_[channel] / 255.0f) * nominal_;
  }

  bool setMin(uint8_t channel) { return setWiper(channel, 0); }
  bool setMax(uint8_t channel) { return setWiper(channel, 255); }
  bool setMid(uint8_t channel) { return setWiper(channel, 127); }

  bool increment(uint8_t channel, uint8_t steps = 1) {
    if (channel > 1) return false;
    unsigned v = wiper_[channel] + steps;
    if (v > 255) v = 255;
    return setWiper(channel, (uint8_t)v);
  }

  bool decrement(uint8_t channel, uint8_t steps = 1) {
    if (channel > 1) return false;
    int v = (int)wiper_[channel] - steps;
    if (v < 0) v = 0;
    return setWiper(channel, (uint8_t)v);
  }

  bool isConnected() { return bus_.probe(address_); }
  void setNominalResistance(float r) { nominal_ = r; }
  uint8_t getAddress() const { return address_; }

 private:
  enum : uint8_t { REG_WRA = 0x00, REG_WRB = 0x01, REG_IVRA = 0x00, REG_IVRB = 0x01, REG_ACR = 0x10 };

  bool writeRegister(uint8_t reg, uint8_t value) {
    uint8_t buf[2] = { reg, value };
    return bus_.write(address_, buf, 2);
  }

  uint8_t readRegister(uint8_t reg) {
    uint8_t v = 0;
    if (!bus_.writeRead(address_, &reg, 1, &v, 1)) return 0;
    return v;
  }

  void updateWiperCache(uint8_t channel) {
    wiper_[channel] = readRegister(channel == POT_A ? REG_IVRA : REG_IVRB);
  }

  Axon::I2CBus& bus_;
  uint8_t address_;
  uint8_t wiper_[2];
  float nominal_;
};

// ═══════════════════════════════════════════════════════════════════════
//  MCP4551 — potenciómetro digital (257 pasos)
// ═══════════════════════════════════════════════════════════════════════
class MCP4551 {
 public:
  enum : uint8_t { ADDRESS_A0_GND = 0x2E, ADDRESS_A0_VCC = 0x2F };
  enum : uint16_t { WIPER_B = 0x000, WIPER_MID = 0x080, WIPER_A = 0x100 };

  explicit MCP4551(uint8_t address = ADDRESS_A0_GND, Axon::I2CBus& b = Axon::bus())
      : bus_(b), address_(address), buffer_(0) {}

  bool begin() { return setWiper(WIPER_MID); }

  bool testConnection() { return bus_.probe(address_); }

  // Rango válido 0x000 (B) a 0x100 (A)
  bool setWiper(uint16_t value) {
    uint8_t buf[2];
    buf[0] = (uint8_t)(((value >> 8) & 0x01) | CMD_WRITE);
    buf[1] = (uint8_t)(value & 0xFF);
    return bus_.write(address_, buf, 2);
  }

  bool incWiper() { uint8_t c = CMD_INC; return bus_.write(address_, &c, 1); }
  bool decWiper() { uint8_t c = CMD_DEC; return bus_.write(address_, &c, 1); }

  // Devuelve -1 si hay error
  int16_t getWiper() {
    uint8_t c = CMD_READ;
    uint8_t r[2];
    if (!bus_.write(address_, &c, 1)) return -1;
    if (!bus_.read(address_, r, 2)) return -1;
    buffer_ = (uint16_t)((r[0] << 8) | r[1]);
    return (int16_t)buffer_;
  }

 private:
  enum : uint8_t { CMD_WRITE = 0x00, CMD_INC = 0x04, CMD_DEC = 0x08, CMD_READ = 0x0C };

  Axon::I2CBus& bus_;
  uint8_t address_;
  uint16_t buffer_;
};

// ═══════════════════════════════════════════════════════════════════════
//  Sensores Axon (dirección = 0x20 + ID, ID 0-8)
//
//    0x10 ADC_ADDRESS_CMD       [ID 0-8]
//    0x11 LED_EFFECT_CMD        [estado]   0 = apagado, >0 = encendido
//    0x12 LED_COLOR_CMD         [R][G][B]
//    0x13 LED_BRIGHTNESS_CMD    [brillo]
//    0x14 POT_VALUE_CMD         [valor 0-255]
//    0x15 SENSOR_FACTORY_R_CMD  (sin datos)
//
//  Dos formas de usarlo:
//    - Varios Axon (uno por bus):   Axon::Device a, b;  a.iniciar(4);  b.iniciar(2);
//                                   a.setPotTodosPorcentaje(10);  b.buscar();
//    - Un solo Axon:                Sensores::iniciar(4);  Sensores::setPot(...)
//                                   (usa un Device global sobre Axon::bus())
// ═══════════════════════════════════════════════════════════════════════
namespace Sensores {

constexpr uint8_t SENSORADD = 0x20;
constexpr uint8_t ID_MAX    = 8;
constexpr uint8_t N_IDS     = ID_MAX + 1;

constexpr uint8_t ADC_ADDRESS_CMD      = 0x10;
constexpr uint8_t LED_EFFECT_CMD       = 0x11;
constexpr uint8_t LED_COLOR_CMD        = 0x12;
constexpr uint8_t LED_BRIGHTNESS_CMD   = 0x13;
constexpr uint8_t POT_VALUE_CMD        = 0x14;
constexpr uint8_t SENSOR_FACTORY_R_CMD = 0x15;

constexpr unsigned REINICIO_BUS_MS = 300;
constexpr uint8_t  POT_NO_FIJADO   = 0xFF;  // marca interna: aún no se escribió

// Pon en false si no quieres mensajes por stderr/stdout
constexpr bool DEBUG_MSG = true;

constexpr uint8_t COLOR_ID[N_IDS][3] = {
  {255,   0,   0},   // 0 Rojo
  {255, 127,   0},   // 1 Naranja
  {255, 255,   0},   // 2 Amarillo
  {127, 255,   0},   // 3 Verde lima
  {  0, 255,   0},   // 4 Verde
  {  0, 255, 255},   // 5 Cian
  {  0,   0, 255},   // 6 Azul
  { 75,   0, 130},   // 7 Indigo
  {148,   0, 211},   // 8 Violeta
};

inline const char* errorTexto(uint8_t err) {
  switch (err) {
    case 1:  return "datos demasiado largos";
    case 2:  return "NACK en la direccion (no responde)";
    case 3:  return "NACK en los datos";
    case 4:  return "error de bus";
    case 5:  return "timeout";
    default: return "error desconocido";
  }
}

// ─── ADC EMG ────────────────────────────────────────────────────────────
// Direcciones de los 8 ADC de un Axon (iguales en todos los Axon; cada uno va en su bus)
constexpr uint8_t N_ADC = 8;
constexpr uint8_t ADC_ADDR[N_ADC] = { 0x50, 0x51, 0x52, 0x54, 0x55, 0x56, 0x58, 0x59 };

// Mismo decodificado que EMGSystem::sensorDataRead()
inline int decodificarADC(const uint8_t d[2]) {
  return ((d[0] & 0x0F) << 6) | ((d[1] & 0xFC) >> 2);
}

inline uint8_t porcentajeAValor(float porcentaje) {
  if (porcentaje < 0)   porcentaje = 0;
  if (porcentaje > 100) porcentaje = 100;
  return (uint8_t)lroundf(porcentaje * 255.0f / 100.0f);
}

}  // namespace Sensores

namespace Axon {

// Un grupo de sensores Axon (IDs 0-8) conectado a UN bus I2C.
// Cada Device lleva su propia lista de sensores presentes y su caché de potenciómetros.
class Device {
 public:
  Device() : own_(), bus_(own_), busNum_(-1), erroresADC_(0) { reiniciarEstado(); }
  // Usa un bus ya existente (p. ej. Axon::bus()) en vez de uno propio
  explicit Device(I2CBus& shared) : own_(), bus_(shared), busNum_(-1), erroresADC_(0) { reiniciarEstado(); }
  Device(const Device&) = delete;
  Device& operator=(const Device&) = delete;

  // Abre /dev/i2c-N (reemplaza a Wire.begin())
  bool iniciar(int busNum) {
    if (!bus_.open(busNum)) {
      fprintf(stderr, "No se pudo abrir /dev/i2c-%d: %s\n", busNum, strerror(bus_.lastErrno()));
      return false;
    }
    busNum_ = busNum;
    return true;
  }

  I2CBus& bus() { return bus_; }
  int busNum() const { return busNum_; }
  bool* presentes() { return presentes_; }
  uint8_t* potCache() { return potCache_; }

  // ─── Utilidades I2C ───────────────────────────────────────────────────
  bool responde(uint8_t id) {
    if (id > Sensores::ID_MAX) return false;
    return bus_.probe(Sensores::SENSORADD + id);
  }

  // Envía [cmd][datos...] al sensor con ese ID, en una sola transacción
  bool enviar(uint8_t id, uint8_t cmd, const uint8_t* datos, uint8_t len) {
    if (id > Sensores::ID_MAX) return false;
    uint8_t buf[9];
    if (len > sizeof(buf) - 1) {
      if (Sensores::DEBUG_MSG)
        fprintf(stderr, "  ! i2c-%d sensor ID %u: %s\n", busNum_, (unsigned)id, Sensores::errorTexto(1));
      return false;
    }
    buf[0] = cmd;
    if (len) std::memcpy(buf + 1, datos, len);
    if (!bus_.write(Sensores::SENSORADD + id, buf, (size_t)len + 1)) {
      if (Sensores::DEBUG_MSG) {
        uint8_t err = bus_.errorCode();
        fprintf(stderr, "  ! i2c-%d sensor ID %u: error I2C %u (%s)\n",
                busNum_, (unsigned)id, (unsigned)err, Sensores::errorTexto(err));
      }
      return false;
    }
    return true;
  }

  // Busca sensores 0x20..0x28. Devuelve cuántos respondieron.
  uint8_t buscar() {
    uint8_t n = 0;
    for (uint8_t id = 0; id < Sensores::N_IDS; id++) {
      presentes_[id] = responde(id);
      if (presentes_[id]) n++;
    }
    if (Sensores::DEBUG_MSG) {
      printf("i2c-%d: sensores encontrados: %u ->", busNum_, (unsigned)n);
      for (uint8_t id = 0; id < Sensores::N_IDS; id++) if (presentes_[id]) printf(" %u", (unsigned)id);
      printf("\n");
    }
    return n;
  }

  bool estaPresente(uint8_t id) const {
    return id <= Sensores::ID_MAX && presentes_[id];
  }

  // ─── Potenciómetro ────────────────────────────────────────────────────
  bool setPot(uint8_t id, uint8_t valor) {            // crudo 0-255
    bool ok = enviar(id, Sensores::POT_VALUE_CMD, &valor, 1);
    if (ok) potCache_[id] = valor;
    return ok;
  }

  bool setPotPorcentaje(uint8_t id, float porcentaje) {   // 0-100
    return setPot(id, Sensores::porcentajeAValor(porcentaje));
  }

  uint8_t setPotTodos(uint8_t valor) {
    uint8_t ok = 0;
    for (uint8_t id = 0; id < Sensores::N_IDS; id++)
      if (presentes_[id] && setPot(id, valor)) ok++;
    return ok;
  }

  uint8_t setPotTodosPorcentaje(float porcentaje) {
    return setPotTodos(Sensores::porcentajeAValor(porcentaje));
  }

  uint8_t getPot(uint8_t id) const {
    return id <= Sensores::ID_MAX ? potCache_[id] : Sensores::POT_NO_FIJADO;
  }

  float getPotPorcentaje(uint8_t id) const {
    uint8_t v = getPot(id);
    return v == Sensores::POT_NO_FIJADO ? -1.0f : v * 100.0f / 255.0f;
  }

  // ─── LED ──────────────────────────────────────────────────────────────
  bool setLedColor(uint8_t id, uint8_t r, uint8_t g, uint8_t b) {
    uint8_t d[3] = { r, g, b };
    return enviar(id, Sensores::LED_COLOR_CMD, d, 3);
  }

  bool setLedOn(uint8_t id, bool on) {
    uint8_t v = on ? 1 : 0;
    return enviar(id, Sensores::LED_EFFECT_CMD, &v, 1);
  }

  bool setLedBrightness(uint8_t id, uint8_t v) {
    return enviar(id, Sensores::LED_BRIGHTNESS_CMD, &v, 1);
  }

  // Cada sensor presente muestra el color de su ID
  void identificar() {
    for (uint8_t id = 0; id < Sensores::N_IDS; id++) {
      if (!presentes_[id]) continue;
      setLedColor(id, Sensores::COLOR_ID[id][0], Sensores::COLOR_ID[id][1], Sensores::COLOR_ID[id][2]);
      setLedOn(id, true);
    }
  }

  // ─── Lectura de los ADC EMG (en el bus de ESTE Axon) ──────────────────
  // Devuelve el valor del ADC en 'addr' o -1 si falla (igual que EMGSystem).
  // Usa el fd que ya está abierto: no abre/cierra /dev/i2c-N en cada muestra.
  int leerADC(uint8_t addr) {
    uint8_t d[2] = { 0, 0 };
    if (!bus_.readFrom(addr, d, 2)) { erroresADC_++; return -1; }
    return Sensores::decodificarADC(d);
  }

  // Lee n ADC seguidos en out[0..n-1] (por defecto los 8 de Sensores::ADC_ADDR).
  // Devuelve cuántas lecturas salieron bien; las fallidas quedan en -1.
  uint8_t leerADCs(int* out, const uint8_t* addrs = Sensores::ADC_ADDR,
                   uint8_t n = Sensores::N_ADC) {
    uint8_t ok = 0;
    for (uint8_t i = 0; i < n; i++) {
      out[i] = leerADC(addrs[i]);
      if (out[i] >= 0) ok++;
    }
    return ok;
  }

  // Lecturas de ADC fallidas desde la última vez que se puso a cero
  uint32_t erroresADC(bool reiniciar = false) {
    uint32_t e = erroresADC_;
    if (reiniciar) erroresADC_ = 0;
    return e;
  }

  // ─── ID y reset ───────────────────────────────────────────────────────
  // Cambia el ID de un sensor. Bloquea ~300 ms (no usar con el muestreo activo).
  bool cambiarId(uint8_t actual, uint8_t nuevo) {
    if (nuevo > Sensores::ID_MAX || actual > Sensores::ID_MAX) return false;
    if (nuevo == actual) return true;
    if (responde(nuevo)) {
      if (Sensores::DEBUG_MSG) fprintf(stderr, "! El ID %u ya lo usa otro sensor\n", (unsigned)nuevo);
      return false;
    }
    if (!enviar(actual, Sensores::ADC_ADDRESS_CMD, &nuevo, 1)) return false;
    delay_ms(Sensores::REINICIO_BUS_MS);
    if (responde(nuevo)) {
      presentes_[actual] = false;
      presentes_[nuevo]  = true;
      potCache_[nuevo]   = potCache_[actual];
      potCache_[actual]  = Sensores::POT_NO_FIJADO;
      return true;
    }
    buscar();
    return false;
  }

  // Valores de fábrica. Bloquea ~300 ms.
  bool factoryReset(uint8_t id) {
    bool ok = enviar(id, Sensores::SENSOR_FACTORY_R_CMD, nullptr, 0);
    delay_ms(Sensores::REINICIO_BUS_MS);
    if (id <= Sensores::ID_MAX) potCache_[id] = Sensores::POT_NO_FIJADO;
    buscar();
    return ok;
  }

 private:
  void reiniciarEstado() {
    for (uint8_t i = 0; i < Sensores::N_IDS; i++) {
      presentes_[i] = false;
      potCache_[i]  = Sensores::POT_NO_FIJADO;
    }
  }

  I2CBus  own_;      // bus propio (se usa con el constructor por defecto)
  I2CBus& bus_;      // el bus que realmente se usa
  int     busNum_;
  bool    presentes_[Sensores::N_IDS];
  uint8_t potCache_[Sensores::N_IDS];
  uint32_t erroresADC_;
};

}  // namespace Axon

// ─── Interfaz de un solo Axon (compatible con el código anterior) ───────
// Todas estas funciones operan sobre un Device global que usa Axon::bus().
namespace Sensores {

inline Axon::Device& dispositivo() {
  static Axon::Device d(Axon::bus());
  return d;
}

inline bool*    presentes() { return dispositivo().presentes(); }
inline uint8_t* potCache()  { return dispositivo().potCache(); }

inline bool    iniciar(int busNum = 4) { return dispositivo().iniciar(busNum); }
inline bool    responde(uint8_t id)    { return dispositivo().responde(id); }
inline bool    enviar(uint8_t id, uint8_t cmd, const uint8_t* d, uint8_t len) { return dispositivo().enviar(id, cmd, d, len); }
inline uint8_t buscar()                { return dispositivo().buscar(); }
inline bool    estaPresente(uint8_t id){ return dispositivo().estaPresente(id); }

inline bool    setPot(uint8_t id, uint8_t v)             { return dispositivo().setPot(id, v); }
inline bool    setPotPorcentaje(uint8_t id, float p)     { return dispositivo().setPotPorcentaje(id, p); }
inline uint8_t setPotTodos(uint8_t v)                    { return dispositivo().setPotTodos(v); }
inline uint8_t setPotTodosPorcentaje(float p)            { return dispositivo().setPotTodosPorcentaje(p); }
inline uint8_t getPot(uint8_t id)                        { return dispositivo().getPot(id); }
inline float   getPotPorcentaje(uint8_t id)              { return dispositivo().getPotPorcentaje(id); }

inline bool setLedColor(uint8_t id, uint8_t r, uint8_t g, uint8_t b) { return dispositivo().setLedColor(id, r, g, b); }
inline bool setLedOn(uint8_t id, bool on)                { return dispositivo().setLedOn(id, on); }
inline bool setLedBrightness(uint8_t id, uint8_t v)      { return dispositivo().setLedBrightness(id, v); }
inline void identificar()                                { dispositivo().identificar(); }

inline int  leerADC(uint8_t addr)                        { return dispositivo().leerADC(addr); }

inline bool cambiarId(uint8_t actual, uint8_t nuevo)     { return dispositivo().cambiarId(actual, nuevo); }
inline bool factoryReset(uint8_t id)                     { return dispositivo().factoryReset(id); }

}  // namespace Sensores
