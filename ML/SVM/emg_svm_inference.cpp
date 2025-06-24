#include "../../lib/EMGSystem.h"

#include "MultiSVM.h"
#include "SVMLoader.h"

#include <chrono>
#include <thread>
#include <vector>
#include <random>
#include <sys/ioctl.h>
#include <sys/socket.h>
#include <netinet/in.h>
#include <arpa/inet.h>


#define SR 250
#define UDPCONN

EMGSystem EMG1(0x59);
EMGSystem EMG2(0x56);

#ifdef UDPCONN
const char* UDP_IP = "192.168.100.9";
const int UDP_PORT = 50043;
#endif

const int sleep_us = 1000000 / SR;



int main() {
  std::cout << "Iniciando sistema EMG en Luckfox..." << std::endl;
  double emg_data[6];
  int n_samples_X, n_features, n_samples_y;
  
  MultiSVM msvm = load_multisvm_from_csv("params/meta.csv", "params");
  
  if (msvm.n_classes == 0 || msvm.models == NULL) {
    fprintf(stderr, "Error: No se pudo cargar el modelo MultiSVM\n");
    return 1;
  }
  
  printf("Modelo cargado exitosamente: %d clases\n", msvm.n_classes);


  try
    {
#ifdef UDPCONN
      
      int sock = socket(AF_INET, SOCK_DGRAM, 0);
      if (sock < 0) {
        perror("Error al crear socket UDP");
        return 1;
      }

      sockaddr_in server_addr{};
      server_addr.sin_family = AF_INET;
      server_addr.sin_port = htons(UDP_PORT);
      inet_pton(AF_INET, UDP_IP, &server_addr.sin_addr);
#endif
      
      EMG1.butter.design(5, 10, 100, SR, "band");  // Butterworth pasa-banda
      EMG1.notch.design(60, 30, SR);
      EMG1.RMS.setup(25);                           // RMS con ventana de 100 mu
      EMG1.EMA.setup(7);                            // EMA de orden 50

      EMG2.butter.design(5, 10, 100, SR, "band");
      EMG2.notch.design(60, 30, SR);
      
      EMG2.RMS.setup(25);                           // RMS con ventana de 100 mu
      EMG2.EMA.setup(7); 
      


      std::cout << "\n=== Procesamiento en tiempo real ===" << std::endl;
      
      int pred = 0;
      float x_test[2] = {0.0, 0.0};
      for (int i = 0; i < SR * 120; i++) {
        emg_data[0] = (float)EMG1.sensorDataRead();
        emg_data[1] = EMG1.butter.filter(emg_data[0]);
	emg_data[1] = EMG1.notch.filter(emg_data[1]);

	emg_data[2] = EMG1.RMS.filter(emg_data[1]);
	emg_data[2] = EMG1.EMA.filter(emg_data[2]);
	emg_data[2] = EMGSystem::sigmoidTF(emg_data[2], 0.003, 0);

        
	emg_data[3] = (float)EMG2.sensorDataRead();
        emg_data[4] = EMG2.butter.filter(emg_data[3]);
	emg_data[4] = EMG2.notch.filter(emg_data[4]);

	emg_data[5] = EMG2.RMS.filter(emg_data[4]);
	emg_data[5] = EMG2.EMA.filter(emg_data[5]);

        emg_data[5] = EMGSystem::sigmoidTF(emg_data[5], 0.003, 0);
	
	x_test[0] = emg_data[2];
	x_test[1] = emg_data[5];
	
        pred = multi_svm_predict(&msvm, x_test);
	
	switch(pred)
	  {
	  case 1:
	    printf("Reposo");
	    break;	     
	  case 2:
            printf("Extension");
            break;
	  case 3:
            printf("Flexion");
            break;
	  case 4:
	    printf("Reposo");
            break;
	  case 5:
	    printf("punio");
            break;
	      
	  }
	printf("\n");
	//printf("Clase predicha: %d\n", pred);
#ifdef UDPCONN
        sendto(sock, (uint8_t*)emg_data, sizeof(emg_data), 0,
               (struct sockaddr*)&server_addr, sizeof(server_addr));
#endif
	
	std::this_thread::sleep_for(std::chrono::microseconds(sleep_us));
      }
      
      free_multi_svm(&msvm);
#ifdef UDPCONN
      close(sock);
#endif

    }
  catch (const std::exception& e)
    {
      std::cerr << "Error: " << e.what() << std::endl;
      return -1;
    }
  return 0;
}

