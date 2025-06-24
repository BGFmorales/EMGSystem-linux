# Archivos fuente y objetos
CPP_SOURCES = ../../lib/EMGSystem.cpp MultiSVM.cpp SVM.cpp SVMLoader.cpp emg_svm_inference.cpp

CPP_OBJECTS = $(CPP_SOURCES:.cpp=.o)

TARGET = emg_SVM_inference

all: $(TARGET)

$(TARGET): $(CPP_OBJECTS)
	$(CXX) $(CXXFLAGS) -o $@ $^ $(LDFLAGS)

%.o: %.cpp
	$(CXX) $(CXXFLAGS) -c $< -o $@

clean:
	rm -f *.o $(TARGET)
