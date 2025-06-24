# Archivos fuente y objetos
CPP_SOURCES = ../../lib/EMGSystem.cpp KNN.cpp two_sensor_inference.cpp
CPP_OBJECTS = $(CPP_SOURCES:.cpp=.o)

TARGET = emg_knn_inference

all: $(TARGET)

$(TARGET): $(CPP_OBJECTS)
	$(CXX) $(CXXFLAGS) -o $@ $^ $(LDFLAGS)

%.o: %.cpp
	$(CXX) $(CXXFLAGS) -c $< -o $@

clean:
	rm -f *.o $(TARGET)
