#include "MultiSVM.h"
#include "SVMLoader.h"
#include <stdio.h>
#include <stdlib.h>

int main() {
    printf("Cargando modelo MultiSVM...\n");
    
    MultiSVM msvm = load_multisvm_from_csv("params/meta.csv", "params");
    
    if (msvm.n_classes == 0 || msvm.models == NULL) {
        fprintf(stderr, "Error: No se pudo cargar el modelo MultiSVM\n");
        return 1;
    }
    
    printf("Modelo cargado exitosamente: %d clases\n", msvm.n_classes);

    // Ejemplo de predicción
    float x_input[2] = {0.1f, 0.25f};
    
    
    int pred = multi_svm_predict(&msvm, x_input);
    
    if (pred >= 0) {
        printf("Clase predicha: %d\n", pred);
        
        // Mostrar scores de cada clase para debug
        printf("Scores por clase:\n");
        for (int i = 0; i < msvm.n_classes; i++) {
            float score = svm_predict(&msvm.models[i], x_input);
            printf("  Clase %d: %.4f\n", i, score);
        }
    } else {
        fprintf(stderr, "Error en la predicción\n");
    }

    // Limpiar memoria
    free_multi_svm(&msvm);
    
    return 0;
}
