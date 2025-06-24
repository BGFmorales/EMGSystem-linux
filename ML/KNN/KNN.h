#ifndef KNN_H
#define KNN_H

typedef struct {
    int n_neighbors;
    int n_features;
    int n_samples;
    float* X_train;
    int* y_train;
} KNNClassifier;

void knn_init(KNNClassifier* knn, int n_neighbors, int n_features, int n_samples,
              const float* X_train, const int* y_train);

void knn_free(KNNClassifier* knn);

int knn_predict(KNNClassifier* knn, const float* x);

float* read_X_train_csv(const char* filename, int* n_samples, int* n_features);

int* read_y_train_csv(const char* filename, int* n_samples);

#endif
