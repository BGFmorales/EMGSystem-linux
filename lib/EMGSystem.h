#ifndef EMGSYSTEM_H
#define EMGSYSTEM_H

#include <iostream>
#include <cmath>
#include <memory>
#include <string>

#include <stdexcept>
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

class EMGSystem {
private:
    uint8_t deviceAddress;
    int busNum;            // -1 = usar I2C_DEVICE (comportamiento original)

public:
    // Constructor. bus = número de /dev/i2c-N; si se omite se usa I2C_DEVICE
    // (/dev/i2c-2), exactamente como antes.
    EMGSystem(uint8_t address, int bus = -1);
    
    // Clase interna para filtro Butterworth
    class ButterworthFilter {
    private:
        float a0, a1, a2, b1, b2;
        float x1, x2, y1, y2;
        int order;
        bool initialized;
        
    public:
        ButterworthFilter();
        void design(int order = 2, float lowcut = 20, float highcut = 450, float fs = 1000, const std::string& type = "band");
        float filter(float input);
        void filter(float* data, int size);
        void reset();
    };

    // Clase interna para filtro cheby2
    
    class Chebyshev2Filter {
    private:
        float a0, a1, a2, b1, b2;
        float x1, x2, y1, y2;
        int order;
        bool initialized;

    public:
        Chebyshev2Filter();
        void design(int order, float lowcut, float highcut, float fs, const std::string& type, float stopband_attenuation = 40.0f);
        float filter(float input);
        void filter(float* data, int size);
        void reset();
    };

    // Clase interna para filtro Notch biquad

    class NotchFilter {
    private:
        float a0, a1, a2;
        float b1, b2;
        float x1, x2, y1, y2;
        bool initialized;
    public:
        NotchFilter();
        void design(float notchFreq = 50.0f, float Q = 30.0f, float fs = 1000.0f);
        float filter(float input);
        void filter(float* data, int size);
        void reset();
    };
    
    // Clase interna para filtro RMS
    class RMSFilter {
    private:
        std::unique_ptr<float[]> buffer;
        int windowSize;
        int index;
        float sumSquares;
        bool initialized;
        
    public:
        RMSFilter();
        void setup(int windlen = 100);
        float filter(float input);
        void filter(float* data, int size);
        void reset();
    };
    
    // Clase interna para filtro EMA
    class EMAFilter {
    private:
        std::unique_ptr<float[]> buffer;
        std::unique_ptr<float[]> weights;
        int order;
        int index;
        bool initialized;
        
        float* generateWeights(double T_end, double T_step, double tau, double G, int& out_size);
        
    public:
        EMAFilter();
        void setup(int size = 50);
        float filter(float input);
        void filter(float* data, int size);
        void reset();
    };
    
    // Clase interna para filtro de Moda Móvil
    class MovingModeFilter {
    private:
        std::unique_ptr<bool[]> buffer;
        int order;
        int index;
        bool initialized;
        
    public:
        MovingModeFilter();
        void setup(int size = 10);
        bool filter(bool input);
        void filter(bool* data, int size);
        void reset();
    };
    
    // Clase interna para normalización
    class StandardScaler {
    private:
        std::unique_ptr<float[]> buffer;
        int windowSize;
        int index;
        int startIndex;
        float scaleFactor;
        bool calibrated;
        bool calibrating;
        
        float calculateMax(float* data, int n);
        
    public:
        StandardScaler();
        void setup(int windowSize = 1000, int startIndex = 500);
        bool calibrate(float input);
        float scale(float input);
        void scale(float* data, int size);
        void reset();
        bool isCalibrated() const { return calibrated; }
    };
    
    // Instancias públicas de los filtros
    ButterworthFilter butter;
    Chebyshev2Filter cheby2;
    ButterworthFilter butter_2;
    NotchFilter notch;
    
    RMSFilter RMS;
    EMAFilter EMA;
    MovingModeFilter MM;
    StandardScaler scaler;
    
    // Funciones de detección
    int sensorDataRead();
    static bool detectThreshold(float signal, float lo_th, float hi_th);
    static bool detectSquareBorder(float signal1, float signal2, 
                                 float lo_th1, float hi_th1, 
                                 float lo_th2, float hi_th2);
    static double sigmoidTF(double x, double B, double c);
    
    // Configuración del dispositivo
    void setAddress(uint8_t address) { deviceAddress = address; }
    uint8_t getAddress() const { return deviceAddress; }
    void setBus(int bus) { busNum = bus; }
    int getBus() const { return busNum; }
    
    // Utilidades para debugging
    void printStatus() const;
};

#endif // EMGSYSTEM_H