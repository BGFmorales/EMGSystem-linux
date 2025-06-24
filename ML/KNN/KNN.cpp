#include <stdio.h>
#include <stdlib.h>
#include <string.h>
#include <math.h>
#include "KNN.h"

void knn_init(KNNClassifier* knn, int n_neighbors, int n_features, int n_samples,
              const float* X_train, const int* y_train) {
    knn->n_neighbors = n_neighbors;
    knn->n_features = n_features;
    knn->n_samples = n_samples;

    knn->X_train = (float*)malloc(sizeof(float) * n_samples * n_features);
    knn->y_train = (int*)malloc(sizeof(int) * n_samples);

    if (!knn->X_train || !knn->y_train) {
        fprintf(stderr, "Error: memoria insuficiente\n");
        exit(1);
    }

    memcpy(knn->X_train, X_train, sizeof(float) * n_samples * n_features);
    memcpy(knn->y_train, y_train, sizeof(int) * n_samples);
}

void knn_free(KNNClassifier* knn) {
    free(knn->X_train);
    free(knn->y_train);
    knn->X_train = NULL;
    knn->y_train = NULL;
}

float distance(const float* a, const float* b, int length) {
    float sum = 0.0f;
    for (int i = 0; i < length; i++) {
        float diff = a[i] - b[i];
        sum += diff * diff;
    }
    return sqrtf(sum);
}

void find_k_nearest(const KNNClassifier* knn, const float* x, int* indices, float* distances) {
    for (int i = 0; i < knn->n_neighbors; i++) {
        distances[i] = 1e30f;
        indices[i] = -1;
    }

    for (int i = 0; i < knn->n_samples; i++) {
        float dist = distance(x, &knn->X_train[i * knn->n_features], knn->n_features);
        for (int j = 0; j < knn->n_neighbors; j++) {
            if (dist < distances[j]) {
                for (int k = knn->n_neighbors - 1; k > j; k--) {
                    distances[k] = distances[k - 1];
                    indices[k] = indices[k - 1];
                }
                distances[j] = dist;
                indices[j] = i;
                break;
            }
        }
    }
}

int knn_predict(KNNClassifier* knn, const float* x) {
    int k = knn->n_neighbors;
    int* nearest_indices = (int*)malloc(sizeof(int) * k);
    float* nearest_distances = (float*)malloc(sizeof(float) * k);

    find_k_nearest(knn, x, nearest_indices, nearest_distances);

    int max_class = -1;
    for (int i = 0; i < knn->n_samples; i++) {
        if (knn->y_train[i] > max_class)
            max_class = knn->y_train[i];
    }

    int* votes = (int*)calloc(max_class + 1, sizeof(int));
    for (int i = 0; i < k; i++) {
        int idx = nearest_indices[i];
        int cls = knn->y_train[idx];
        votes[cls]++;
    }

    int predicted_class = 0;
    int max_votes = votes[0];
    for (int c = 1; c <= max_class; c++) {
        if (votes[c] > max_votes) {
            max_votes = votes[c];
            predicted_class = c;
        }
    }

    free(votes);
    free(nearest_indices);
    free(nearest_distances);
    return predicted_class;
}

float* read_X_train_csv(const char* filename, int* n_samples, int* n_features) {
    FILE* f = fopen(filename, "r");
    if (!f) {
        perror("Error al abrir X_train.csv");
        return NULL;
    }

    char line[1024];
    *n_samples = 0;
    *n_features = 0;

    while (fgets(line, sizeof(line), f)) {
        if (*n_samples == 0) {
            char* tmp = strdup(line);
            char* token = strtok(tmp, ",");
            while (token) {
                (*n_features)++;
                token = strtok(NULL, ",");
            }
            free(tmp);
        }
        (*n_samples)++;
    }

    float* data = (float*)malloc(sizeof(float) * (*n_samples) * (*n_features));
    fseek(f, 0, SEEK_SET);

    int row = 0;
    while (fgets(line, sizeof(line), f)) {
        char* token = strtok(line, ",");
        int col = 0;
        while (token && col < *n_features) {
            data[row * (*n_features) + col] = strtof(token, NULL);
            token = strtok(NULL, ",");
            col++;
        }
        row++;
    }

    fclose(f);
    return data;
}

int* read_y_train_csv(const char* filename, int* n_samples) {
    FILE* f = fopen(filename, "r");
    if (!f) {
        perror("Error al abrir y_train.csv");
        return NULL;
    }

    char line[128];
    *n_samples = 0;
    while (fgets(line, sizeof(line), f)) {
        (*n_samples)++;
    }

    int* labels = (int*)malloc(sizeof(int) * (*n_samples));
    fseek(f, 0, SEEK_SET);
    int idx = 0;
    while (fgets(line, sizeof(line), f)) {
        labels[idx++] = atoi(line);
    }

    fclose(f);
    return labels;
}
