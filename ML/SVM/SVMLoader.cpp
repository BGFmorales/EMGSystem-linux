#include "SVMLoader.h"
#include <stdio.h>
#include <stdlib.h>
#include <string.h>

float* read_vector_csv(const char* filename, int* length) {
    FILE* f = fopen(filename, "r");
    if (!f) {
        fprintf(stderr, "Error abriendo archivo: %s\n", filename);
        return NULL;
    }

    float* buffer = (float*)malloc(1024 * sizeof(float)); // up to 1024 elems
    if (!buffer) {
        fclose(f);
        return NULL;
    }
    
    int count = 0;
    char line[4096];
    
    // Leer línea por línea para manejar diferentes formatos
    while (fgets(line, sizeof(line), f) && count < 1024) {
        char* token = strtok(line, ",\n\r");
        while (token && count < 1024) {
            buffer[count] = strtof(token, NULL);
            count++;
            token = strtok(NULL, ",\n\r");
        }
    }
    
    fclose(f);
    *length = count;
    
    // Redimensionar al tamaño exacto
    buffer = (float*)realloc(buffer, count * sizeof(float));
    return buffer;
}

float* read_matrix_csv(const char* filename, int* rows, int* cols) {
    FILE* f = fopen(filename, "r");
    if (!f) {
        fprintf(stderr, "Error abriendo archivo: %s\n", filename);
        return NULL;
    }

    char line[4096];
    *rows = 0;
    *cols = 0;
    
    // Contar filas y columnas primero
    while (fgets(line, sizeof(line), f)) {
        if (*rows == 0) {
            // Contar columnas en la primera fila
            char* temp_line = strdup(line);
            char* token = strtok(temp_line, ",\n\r");
            while (token) {
                (*cols)++;
                token = strtok(NULL, ",\n\r");
            }
            free(temp_line);
        }
        (*rows)++;
    }
    
    // Asignar memoria
    float* data = (float*)malloc(sizeof(float) * (*rows) * (*cols));
    if (!data) {
        fclose(f);
        return NULL;
    }
    
    // Volver al inicio del archivo
    rewind(f);
    
    int idx = 0;
    while (fgets(line, sizeof(line), f)) {
        char* token = strtok(line, ",\n\r");
        while (token) {
            data[idx++] = strtof(token, NULL);
            token = strtok(NULL, ",\n\r");
        }
    }

    fclose(f);
    return data;
}

float read_scalar_csv(const char* filename) {
    FILE* f = fopen(filename, "r");
    if (!f) {
        fprintf(stderr, "Error abriendo archivo: %s\n", filename);
        return 0.0f;
    }
    float val = 0.0f;
    if (fscanf(f, "%f", &val) != 1) {
        fprintf(stderr, "Error leyendo valor de %s\n", filename);
    }
    fclose(f);
    return val;
}

KernelType read_kernel_type(const char* filename) {
    FILE* f = fopen(filename, "r");
    if (!f) {
        fprintf(stderr, "Error abriendo archivo: %s, usando LINEAR por defecto\n", filename);
        return KERNEL_LINEAR;
    }

    char str[32];
    if (fscanf(f, "%31s", str) != 1) {
        fprintf(stderr, "Error leyendo kernel de %s\n", filename);
        fclose(f);
        return KERNEL_LINEAR;
    }
    fclose(f);

    if (strcmp(str, "rbf") == 0 || strcmp(str, "RBF") == 0) return KERNEL_RBF;
    return KERNEL_LINEAR;
}

SVMModel load_model_from_csv(const char* base_path, int class_id, int n_features) {
    char path[512];

    // support vectors
    snprintf(path, sizeof(path), "%s/support_vectors_class%d.csv", base_path, class_id);
    int sv_rows = 0, sv_cols = 0;
    float* sv = read_matrix_csv(path, &sv_rows, &sv_cols);
    
    if (!sv) {
        fprintf(stderr, "Error cargando support vectors para clase %d\n", class_id);
        SVMModel empty = {0};
        return empty;
    }

    // coefficients
    snprintf(path, sizeof(path), "%s/coefficients_class%d.csv", base_path, class_id);
    int coef_len = 0;
    float* coef = read_vector_csv(path, &coef_len);
    
    if (!coef) {
        fprintf(stderr, "Error cargando coefficients para clase %d\n", class_id);
        free(sv);
        SVMModel empty = {0};
        return empty;
    }

    // bias
    snprintf(path, sizeof(path), "%s/bias_class%d.csv", base_path, class_id);
    float bias = read_scalar_csv(path);

    // kernel
    snprintf(path, sizeof(path), "%s/kernel_class%d.csv", base_path, class_id);
    KernelType kernel = read_kernel_type(path);

    // gamma
    snprintf(path, sizeof(path), "%s/gamma_class%d.csv", base_path, class_id);
    float gamma = read_scalar_csv(path);

    SVMModel model = {
        .n_support_vectors = sv_rows,
        .n_features = sv_cols,
        .support_vectors = sv,
        .coefficients = coef,
        .bias = bias,
        .kernel = kernel,
        .gamma = gamma
    };
    
    printf("Cargado modelo clase %d: %d SVs, %d features, kernel=%s, gamma=%.4f, bias=%.4f\n",
           class_id, sv_rows, sv_cols, 
           (kernel == KERNEL_RBF) ? "RBF" : "LINEAR", gamma, bias);
    
    return model;
}

MultiSVM load_multisvm_from_csv(const char* meta_path, const char* base_path) {
    FILE* f = fopen(meta_path, "r");
    if (!f) {
        fprintf(stderr, "Error abriendo meta.csv: %s\n", meta_path);
        MultiSVM empty = {0};
        return empty;
    }

    int n_classes = 0, n_features = 0;
    char kernel_str[32];
    float gamma = 0.0f;
    
    // Leer metadatos
    if (fscanf(f, "%d,%d,%31[^,],%f", &n_classes, &n_features, kernel_str, &gamma) != 4) {
        fprintf(stderr, "Error leyendo formato de meta.csv\n");
        fclose(f);
        MultiSVM empty = {0};
        return empty;
    }
    fclose(f);

    printf("Cargando MultiSVM: %d clases, %d features, kernel=%s, gamma=%.4f\n",
           n_classes, n_features, kernel_str, gamma);

    SVMModel* models = (SVMModel*)malloc(sizeof(SVMModel) * n_classes);
    if (!models) {
        fprintf(stderr, "Error asignando memoria para modelos\n");
        MultiSVM empty = {0};
        return empty;
    }
    
    for (int i = 0; i < n_classes; i++) {
        models[i] = load_model_from_csv(base_path, i, n_features);
        if (models[i].support_vectors == NULL) {
            // Error cargando modelo, limpiar y salir
            for (int j = 0; j < i; j++) {
                free_svm_model(&models[j]);
            }
            free(models);
            MultiSVM empty = {0};
            return empty;
        }
    }

    MultiSVM msvm = {
        .n_classes = n_classes,
        .models = models
    };
    return msvm;
}