#include <iostream>
#include <fcntl.h>
#include <unistd.h>
#include <linux/i2c-dev.h>
#include <sys/ioctl.h>
#include <sys/socket.h>
#include <netinet/in.h>
#include <arpa/inet.h>
#include <cstring>
#include <chrono>
#include <thread>

#define I2C_DEVICE "/dev/i2c-2"
#define SAMPLE_RATE_HZ 500
#define SENSOR_COUNT 2

// Dirección IP y puerto del receptor UDP
const char* UDP_IP = "192.168.100.14"; // Cambia esto a la IP de destino
const int UDP_PORT = 50043;

// Prototipo
int sensorDataRead(unsigned char sensor_addr);

int main() {
    unsigned char sensors_addrs[SENSOR_COUNT] = {0x51, 0x56};
    double emg_data[SENSOR_COUNT] = {0};

    // Crear socket UDP
    int sock = socket(AF_INET, SOCK_DGRAM, 0);
    if (sock < 0) {
        perror("Error al crear socket UDP");
        return 1;
    }

    sockaddr_in server_addr{};
    server_addr.sin_family = AF_INET;
    server_addr.sin_port = htons(UDP_PORT);
    inet_pton(AF_INET, UDP_IP, &server_addr.sin_addr);

    // Intervalo de muestreo
    const int sleep_us = 1000000 / SAMPLE_RATE_HZ;

    while (true) {
        // Leer sensores y llenar arreglo emg_data
        for (int i = 0; i < SENSOR_COUNT; i++) {
            int value = sensorDataRead(sensors_addrs[i]);
            emg_data[i] = (double)(value);
        }

        // Enviar el buffer binario como lo hace ESP32
        sendto(sock, (uint8_t*)emg_data, sizeof(emg_data), 0,
               (struct sockaddr*)&server_addr, sizeof(server_addr));

        std::this_thread::sleep_for(std::chrono::microseconds(sleep_us));
    }

    close(sock);
    return 0;
}

int sensorDataRead(unsigned char sensor_addr) {
    int file;
    uint8_t data[2] = {0, 0};

    if ((file = open(I2C_DEVICE, O_RDWR)) < 0) {
        perror("No se pudo abrir el dispositivo I2C");
        return -1;
    }

    if (ioctl(file, I2C_SLAVE, sensor_addr) < 0) {
        perror("No se pudo seleccionar el esclavo I2C");
        close(file);
        return -1;
    }

    if (read(file, data, 2) != 2) {
        perror("No se pudo leer del sensor");
        close(file);
        return -1;
    }

    close(file);
    return ((data[0] & 0x0F) << 6) | ((data[1] & 0xFC) >> 2);
}
