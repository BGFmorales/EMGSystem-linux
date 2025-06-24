#include "../lib/EMGSystem.h"
#include <chrono>
#include <thread>
#include <vector>
#include <random>
#include <sys/ioctl.h>
#include <sys/socket.h>
#include <netinet/in.h>
#include <arpa/inet.h>

#define SR 200

const char* UDP_IP = "192.168.100.13"; // Cambia esto a la IP de destino
const int UDP_PORT = 50043;
const int sleep_us = 1000000 / SR;


int main() {
  std::cout << "Iniciando sistema EMG en Luckfox..." << std::endl;
  int n_emg = 6;

  EMGSystem EMG[] = {
    EMGSystem(0x50),
    EMGSystem(0x51),
    EMGSystem(0x52),
    //EMGSystem(0x54),
    //EMGSystem(0x55),
    EMGSystem(0x56),
    EMGSystem(0x58),
    EMGSystem(0x59),
    //EMGSystem(0x5A)
  };

  double emg_data[n_emg];
 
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

      
      for(int i = 0; i < n_emg; i++)
	{
	  EMG[i].notch.design(61, 30, SR);
	  EMG[i].butter.design(4, 8, 100, SR, "band");
	  //EMG[i].RMS.setup(50);
	  //EMG[i].EMA.setup(5); 
	}
      
      

      std::cout << "\n=== Procesamiento en tiempo real ===" << std::endl;
      
  while(true)
	{
	auto start = std::chrono::high_resolution_clock::now();

	for (int j = 0; j < n_emg; j++) {
	  float raw = EMG[j].sensorDataRead();
	  //float notch = EMG[j].notch.filter(raw);
	  float filtered = EMG[j].butter.filter(raw);
	  
	  emg_data[j] = raw;
	  //emg_data[j + n_emg] = filtered;
	}
	
	sendto(sock, (uint8_t*)emg_data, sizeof(emg_data), 0,
	       (struct sockaddr*)&server_addr, sizeof(server_addr));

	auto end = std::chrono::high_resolution_clock::now();
	auto duration = std::chrono::duration_cast<std::chrono::microseconds>(end - start).count();

	if (duration < sleep_us)
	  {
	    std::this_thread::sleep_for(std::chrono::microseconds(sleep_us - duration));
	  }
        
      }
      close(sock);
    }
   
  catch(const std::exception& e)
    {
      std::cerr << "Error: " << e.what() << std::endl;
      return -1;
    }
  return 0;
}

