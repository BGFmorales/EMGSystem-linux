# Ex 1. es un ejemplo que lee unicamente un sensor y hace un stream por UDP de:
* Señal cruda
* Filtrada
* Envolvente RMS
* La envolvente escalada con una función sigmoide

```
g++ -std=c++14 -O2 -Wall -o emg_test ../lib/EMGSystem.cpp ex_1.cpp -lm
```

# Ex 2. es un ejemplo que lee 2 sensores:
* Señal cruda
* Filtrada
* La envolvente escalada con una función sigmoide

```
g++ -std=c++14 -O2 -Wall -o emg_test ../lib/EMGSystem.cpp ex_2.cpp -lm
```

# Ex 3. es un ejemplo que lee un arreglo de N sensores y hace el stream de sus datos crudos:

```
g++ -std=c++14 -O2 -Wall -o emg_test ../lib/EMGSystem.cpp ex_3.cpp -lm
```

