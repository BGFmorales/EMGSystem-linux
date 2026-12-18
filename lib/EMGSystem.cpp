#include "EMGSystem.h"

// Constructor principal
EMGSystem::EMGSystem(uint8_t address, int bus) : deviceAddress(address), busNum(bus) {
    // Los filtros se inicializan automáticamente
}

// ==================== BUTTERWORTH FILTER ====================
EMGSystem::ButterworthFilter::ButterworthFilter() : 
    a0(0), a1(0), a2(0), b1(0), b2(0),
    x1(0), x2(0), y1(0), y2(0),
    order(2), initialized(false) {}

void EMGSystem::ButterworthFilter::design(int order, float lowcut, float highcut, float fs, const std::string& type) {
    this->order = order;
    
    float nyq = fs / 2.0f;
    float w0, alpha;
    
    if (type == "band") {
        float low = lowcut / nyq;
        float high = highcut / nyq;
        w0 = 2.0f * M_PI * sqrt(low * high);
        float bw = high - low;
        alpha = sin(w0) * sinh(log(2.0f) / 2.0f * bw * w0 / sin(w0));
    } else {
        float cutoff = (type == "low") ? highcut : lowcut;
        float normalized = cutoff / nyq;
        w0 = 2.0f * M_PI * normalized;
        alpha = sin(w0) / (2.0f * sqrt(2));
    }
    
    float cos_w0 = cos(w0);
    float a0_norm = 1.0f + alpha;
    
    if (type == "band") {
        a0 = alpha / a0_norm; 
        a1 = 0; 
        a2 = -alpha / a0_norm;
        b1 = -2 * cos_w0 / a0_norm; 
        b2 = (1 - alpha) / a0_norm;
    } else if (type == "low") {
        a0 = (1 - cos_w0) / 2 / a0_norm;
        a1 = (1 - cos_w0) / a0_norm;
        a2 = (1 - cos_w0) / 2 / a0_norm;
        b1 = -2 * cos_w0 / a0_norm;
        b2 = (1 - alpha) / a0_norm;
    } else if (type == "high") {
        a0 = (1 + cos_w0) / 2 / a0_norm;
        a1 = -(1 + cos_w0) / a0_norm;
        a2 = (1 + cos_w0) / 2 / a0_norm;
        b1 = -2 * cos_w0 / a0_norm;
        b2 = (1 - alpha) / a0_norm;
    }
    
    initialized = true;
}

float EMGSystem::ButterworthFilter::filter(float input) {
    if (!initialized) return input;
    
    float output = a0 * input + a1 * x1 + a2 * x2 - b1 * y1 - b2 * y2;
    
    // Actualizar historiales
    x2 = x1; x1 = input;
    y2 = y1; y1 = output;
    
    return output;
}

void EMGSystem::ButterworthFilter::filter(float* data, int size) {
    if (!initialized || !data || size <= 0) return;
    
    for (int i = 0; i < size; i++) {
        data[i] = filter(data[i]);
    }
}

void EMGSystem::ButterworthFilter::reset() {
    x1 = x2 = y1 = y2 = 0.0f;
}


// ==================== CHEBYSHEV TYPE II FILTER ====================
EMGSystem::Chebyshev2Filter::Chebyshev2Filter() : 
    a0(0), a1(0), a2(0), b1(0), b2(0),
    x1(0), x2(0), y1(0), y2(0),
    order(2), initialized(false) {}

void EMGSystem::Chebyshev2Filter::design(int order, float lowcut, float highcut, float fs, 
                                        const std::string& type, float stopband_attenuation) {
    this->order = order;
    
    float nyq = fs / 2.0f;
    float w0, alpha, beta;
    
    // Convertir atenuación de stopband de dB a factor lineal
    float epsilon_s = sqrt(pow(10, stopband_attenuation / 10.0f) - 1);
    
    if (type == "notch") {
        // Para filtro notch, usar la frecuencia central
        float center_freq = sqrt(lowcut * highcut);
        float bandwidth = highcut - lowcut;
        
        float normalized_center = center_freq / nyq;
        float normalized_bw = bandwidth / nyq;
        
        w0 = 2.0f * M_PI * normalized_center;
        
        // Calcular Q factor para el notch
        float Q = center_freq / bandwidth;
        alpha = sin(w0) / (2.0f * Q);
        
        // Coeficientes para filtro notch (band-stop)
        float cos_w0 = cos(w0);
        float a0_norm = 1.0f + alpha;
        
        a0 = 1.0f / a0_norm;
        a1 = -2.0f * cos_w0 / a0_norm;
        a2 = 1.0f / a0_norm;
        b1 = -2.0f * cos_w0 / a0_norm;
        b2 = (1.0f - alpha) / a0_norm;
        
    } else if (type == "band") {
        float low = lowcut / nyq;
        float high = highcut / nyq;
        w0 = 2.0f * M_PI * sqrt(low * high);
        float bw = high - low;
        
        // Modificar alpha para Chebyshev Type II
        alpha = sin(w0) * sinh(asinh(epsilon_s) / order) / epsilon_s;
        beta = cos(w0);
        
        float a0_norm = 1.0f + alpha;
        
        // Coeficientes para bandpass Chebyshev Type II
        a0 = alpha / a0_norm;
        a1 = 0;
        a2 = -alpha / a0_norm;
        b1 = -2 * beta / a0_norm;
        b2 = (1 - alpha) / a0_norm;
        
    } else {
        float cutoff = (type == "low") ? highcut : lowcut;
        float normalized = cutoff / nyq;
        w0 = 2.0f * M_PI * normalized;
        
        // Calcular parámetros Chebyshev Type II
        float theta = M_PI / (2.0f * order);
        alpha = sin(w0) * sinh(asinh(epsilon_s) / order);
        beta = cos(w0);
        
        float a0_norm = 1.0f + alpha;
        
        if (type == "low") {
            // Lowpass Chebyshev Type II
            float k = sin(w0 / 2.0f) / cos(w0 / 2.0f); // tan(w0/2)
            float k2 = k * k;
            float norm = 1.0f + sqrt(2) * k + k2;
            
            a0 = k2 / norm;
            a1 = 2 * k2 / norm;
            a2 = k2 / norm;
            b1 = (2 * (k2 - 1)) / norm;
            b2 = (1 - sqrt(2) * k + k2) / norm;
            
        } else if (type == "high") {
            // Highpass Chebyshev Type II
            float k = cos(w0 / 2.0f) / sin(w0 / 2.0f); // cot(w0/2)
            float k2 = k * k;
            float norm = 1.0f + sqrt(2) * k + k2;
            
            a0 = 1.0f / norm;
            a1 = -2.0f / norm;
            a2 = 1.0f / norm;
            b1 = (2 * (1 - k2)) / norm;
            b2 = (1 - sqrt(2) * k + k2) / norm;
        }
    }
    
    initialized = true;
}

float EMGSystem::Chebyshev2Filter::filter(float input) {
    if (!initialized) return input;
    
    float output = a0 * input + a1 * x1 + a2 * x2 - b1 * y1 - b2 * y2;
    
    // Actualizar historiales
    x2 = x1; x1 = input;
    y2 = y1; y1 = output;
    
    return output;
}

void EMGSystem::Chebyshev2Filter::filter(float* data, int size) {
    if (!initialized || !data || size <= 0) return;
    
    for (int i = 0; i < size; i++) {
        data[i] = filter(data[i]);
    }
}

void EMGSystem::Chebyshev2Filter::reset() {
    x1 = x2 = y1 = y2 = 0.0f;
}
// ==================== NOTCH FILTER ====================
EMGSystem::NotchFilter::NotchFilter() : 
    a0(1.0f), a1(0.0f), a2(0.0f),
    b1(0.0f), b2(0.0f),
    x1(0.0f), x2(0.0f), y1(0.0f), y2(0.0f),
    initialized(false) {}

void EMGSystem::NotchFilter::design(float notchFreq, float Q, float fs) {
    float nyq = fs / 2.0f;
    float w0 = 2.0f * M_PI * notchFreq / fs;
    float cos_w0 = cos(w0);
    float sin_w0 = sin(w0);
    float alpha = sin_w0 / (2.0f * Q);

    float a0_norm = 1.0f + alpha;
    
    a0 = 1.0f / a0_norm;
    a1 = -2.0f * cos_w0 / a0_norm;
    a2 = 1.0f / a0_norm;
    b1 = a1;
    b2 = (1.0f - alpha) / a0_norm;

    initialized = true;
}

float EMGSystem::NotchFilter::filter(float input) {
    if (!initialized) return input;

    float output = a0 * input + a1 * x1 + a2 * x2 - b1 * y1 - b2 * y2;

    // Actualizar historiales
    x2 = x1; x1 = input;
    y2 = y1; y1 = output;

    return output;
}

void EMGSystem::NotchFilter::filter(float* data, int size) {
    if (!initialized || !data || size <= 0) return;

    for (int i = 0; i < size; i++) {
        data[i] = filter(data[i]);
    }
}

void EMGSystem::NotchFilter::reset() {
    x1 = x2 = y1 = y2 = 0.0f;
}

// ==================== RMS FILTER ====================
EMGSystem::RMSFilter::RMSFilter() : 
    windowSize(100), index(0), sumSquares(0.0f), initialized(false) {}

void EMGSystem::RMSFilter::setup(int windlen) {
    if (windlen <= 0) {
        throw std::invalid_argument("Window length must be positive");
    }
    
    windowSize = windlen;
    buffer = std::make_unique<float[]>(windowSize);
    
    // Inicializar buffer
    for (int i = 0; i < windowSize; i++) {
        buffer[i] = 0.0f;
    }
    
    index = 0;
    sumSquares = 0.0f;
    initialized = true;
}

float EMGSystem::RMSFilter::filter(float input) {
    if (!initialized) return input;
    
    // Remover el valor anterior
    float oldValue = buffer[index];
    sumSquares -= oldValue * oldValue;
    
    // Agregar el nuevo valor
    buffer[index] = input;
    sumSquares += input * input;
    
    // Avanzar el índice circular
    index = (index + 1) % windowSize;
    
    return sqrt(sumSquares / windowSize);
}

void EMGSystem::RMSFilter::filter(float* data, int size) {
    if (!initialized || !data || size <= 0) return;
    
    for (int i = 0; i < size; i++) {
        data[i] = filter(data[i]);
    }
}

void EMGSystem::RMSFilter::reset() {
    if (!initialized) return;
    
    for (int i = 0; i < windowSize; i++) {
        buffer[i] = 0.0f;
    }
    index = 0;
    sumSquares = 0.0f;
}

// ==================== EMA FILTER ====================
EMGSystem::EMAFilter::EMAFilter() : 
    order(50), index(0), initialized(false) {}

void EMGSystem::EMAFilter::setup(int size) {
    if (size <= 0) {
        throw std::invalid_argument("Filter size must be positive");
    }
    
    order = size;
    buffer = std::make_unique<float[]>(order);
    weights = std::unique_ptr<float[]>(generateWeights(5.0, 1.0, 0.7, 1.0, order));
    
    // Inicializar buffer
    for (int i = 0; i < order; i++) {
        buffer[i] = 0.0f;
    }
    
    index = 0;
    initialized = true;
}

float* EMGSystem::EMAFilter::generateWeights(double T_end, double T_step, double tau, double G, int& out_size) {
    int size = (int)(T_end / T_step);
    out_size = size;
    
    float* h_out = new float[size];
    double sum_h = 0.0;
    
    for (int i = 0; i < size; i++) {
        double t = i * T_step;
        h_out[i] = (G / tau) * (1.0 - exp(-t / tau));
        sum_h += h_out[i];
    }
    
    // Normalizar
    for (int i = 0; i < size; i++) {
        h_out[i] /= sum_h;
        h_out[i] *= T_end;
    }
    
    return h_out;
}

float EMGSystem::EMAFilter::filter(float input) {
    if (!initialized) return input;
    
    buffer[index] = input;
    
    float output = 0.0f;
    for (int i = 0; i < order; i++) {
        output += weights[i] * buffer[i];
    }
    
    index = (index + 1) % order;
    return output;
}

void EMGSystem::EMAFilter::filter(float* data, int size) {
    if (!initialized || !data || size <= 0) return;
    
    for (int i = 0; i < size; i++) {
        data[i] = filter(data[i]);
    }
}

void EMGSystem::EMAFilter::reset() {
    if (!initialized) return;
    
    for (int i = 0; i < order; i++) {
        buffer[i] = 0.0f;
    }
    index = 0;
}

// ==================== MOVING MODE FILTER ====================
EMGSystem::MovingModeFilter::MovingModeFilter() : 
    order(10), index(0), initialized(false) {}

void EMGSystem::MovingModeFilter::setup(int size) {
    if (size <= 0) {
        throw std::invalid_argument("Filter size must be positive");
    }
    
    order = size;
    buffer = std::make_unique<bool[]>(order);
    
    for (int i = 0; i < order; i++) {
        buffer[i] = false;
    }
    
    index = 0;
    initialized = true;
}

bool EMGSystem::MovingModeFilter::filter(bool input) {
    if (!initialized) return input;
    
    buffer[index] = input;
    index = (index + 1) % order;
    
    int trueCount = 0;
    for (int i = 0; i < order; i++) {
        if (buffer[i]) trueCount++;
    }
    
    return trueCount > (order / 2);
}

void EMGSystem::MovingModeFilter::filter(bool* data, int size) {
    if (!initialized || !data || size <= 0) return;
    
    for (int i = 0; i < size; i++) {
        data[i] = filter(data[i]);
    }
}

void EMGSystem::MovingModeFilter::reset() {
    if (!initialized) return;
    
    for (int i = 0; i < order; i++) {
        buffer[i] = false;
    }
    index = 0;
}

// ==================== STANDARD SCALER ====================
EMGSystem::StandardScaler::StandardScaler() : 
    windowSize(1000), index(0), startIndex(500), 
    scaleFactor(1.0f), calibrated(false), calibrating(false) {}

void EMGSystem::StandardScaler::setup(int windowSize, int startIndex) {
    if (windowSize <= 0 || startIndex < 0) {
        throw std::invalid_argument("Invalid window size or start index");
    }
    
    this->windowSize = windowSize;
    this->startIndex = startIndex;
    buffer = std::make_unique<float[]>(windowSize);
    
    for (int i = 0; i < windowSize; i++) {
        buffer[i] = 0.0f;
    }
    
    index = 0;
    calibrated = false;
    calibrating = false;
}

float EMGSystem::StandardScaler::calculateMax(float* data, int n) {
    float maxVal = 0.0f;
    for (int i = 0; i < n; i++) {
        if (data[i] > maxVal) maxVal = data[i];
    }
    return maxVal > 0.0f ? maxVal : 1.0f;
}

bool EMGSystem::StandardScaler::calibrate(float input) {
    if (calibrated) return true;
    
    if (!calibrating) {
        if (index == startIndex) {
            calibrating = true;
            index = 0;
        } else {
            index++;
            return false;
        }
    }
    
    if (index < windowSize) {
        buffer[index++] = input;
        return false;
    } else if (index == windowSize) {
        scaleFactor = calculateMax(buffer.get(), windowSize);
        calibrated = true;
        return true;
    }
    
    return calibrated;
}

float EMGSystem::StandardScaler::scale(float input) {
    return calibrated ? (input / scaleFactor) : input;
}

void EMGSystem::StandardScaler::scale(float* data, int size) {
    if (!calibrated || !data || size <= 0) return;
    
    for (int i = 0; i < size; i++) {
        data[i] = scale(data[i]);
    }
}

void EMGSystem::StandardScaler::reset() {
    index = 0;
    calibrated = false;
    calibrating = false;
    scaleFactor = 1.0f;
}

// ==================== UTILITY FUNCTIONS ====================
bool EMGSystem::detectThreshold(float signal, float lo_th, float hi_th) {
    return (signal > lo_th) && (signal < hi_th);
}

bool EMGSystem::detectSquareBorder(float signal1, float signal2, 
                                 float lo_th1, float hi_th1, 
                                 float lo_th2, float hi_th2) {
    return detectThreshold(signal1, lo_th1, hi_th1) && 
           detectThreshold(signal2, lo_th2, hi_th2);
}

double EMGSystem::sigmoidTF(double x, double B, double c) {
    return 2.0 / (1.0 + exp(B * (c - x))) - 1.0;
}

void EMGSystem::printStatus() const {
    printf("EMGSystem Status:\n");
}

int EMGSystem::sensorDataRead() {
    int file;
    uint8_t data[2] = {0, 0};

    char path[32];
    if (busNum < 0) {
        snprintf(path, sizeof(path), "%s", I2C_DEVICE);
    } else {
        snprintf(path, sizeof(path), "/dev/i2c-%d", busNum);
    }

    if ((file = open(path, O_RDWR)) < 0) {
        perror("No se pudo abrir el dispositivo I2C");
        return -1;
    }

    if (ioctl(file, I2C_SLAVE, deviceAddress) < 0) {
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
    
    // 12 bits
    return ((data[0] & 0x0F) * 256) + data[1];
    // 10 bits
    return ((data[0] & 0x0F) << 6) | ((data[1] & 0xFC) >> 2);

}

