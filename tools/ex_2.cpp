#include "../lib/EMGSystem.h"
#include <chrono>
#include <thread>
#include <vector>
#include <random>
#include <sys/ioctl.h>
#include <sys/socket.h>
#include <netinet/in.h>
#include <arpa/inet.h>

#define SR 250

EMGSystem EMG1(0x58);
EMGSystem EMG2(0x56);


const char* UDP_IP = "192.168.100.9"; // Cambia esto a la IP de destino
const int UDP_PORT = 50043;


const int sleep_us = 1000000 / SR;


int main() {
  std::cout << "Iniciando sistema EMG en Luckfox..." << std::endl;
  double emg_data[6];
 
  try
    {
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

      EMG1.butter.design(5, 10, 100, SR, "band");  // Butterworth pasa-banda
      EMG1.RMS.setup(100);                           // RMS con ventana de 100 mu
      EMG1.EMA.setup(50);                            // EMA de orden 50

      EMG2.butter.design(5, 10, 100, SR, "band");  // Butterworth pasa-banda
      EMG2.RMS.setup(100);                           // RMS con ventana de 100 mu
      EMG2.EMA.setup(50); 
      


      std::cout << "\n=== Procesamiento en tiempo real ===" << std::endl;
      
      
      for (int i = 0; i < SR * 50; i++) {
        emg_data[0] = (float)EMG1.sensorDataRead();
        emg_data[1] = EMG1.butter.filter(emg_data[0]);
        emg_data[2] = EMG1.RMS.filter(emg_data[1]);
	emg_data[2] = EMGSystem::sigmoidTF(emg_data[2], 0.0027, 0);
	// Threshhold
	
	// MM
	
	emg_data[3] = (float)EMG2.sensorDataRead();
        emg_data[4] = EMG2.butter.filter(emg_data[3]);
        emg_data[5] = EMG2.RMS.filter(emg_data[4]);
        emg_data[5] = EMGSystem::sigmoidTF(emg_data[5], 0.0027, 0);
	
	
	
        
        sendto(sock, (uint8_t*)emg_data, sizeof(emg_data), 0,
               (struct sockaddr*)&server_addr, sizeof(server_addr));

	std::this_thread::sleep_for(std::chrono::microseconds(sleep_us));
      }
      close(sock);

    }
  catch (const std::exception& e)
    {
      std::cerr << "Error: " << e.what() << std::endl;
      return -1;
    }
  return 0;
}

