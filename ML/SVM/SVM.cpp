#include "SVM.h"
#include <math.h>
#include <stdlib.h>

static float linear_kernel(const float* x, const float* y, int len) {
    float sum = 0.0f;
    for (int i = 0; i < len; i++)
        sum += x[i] * y[i];
    return sum;
}

static float rbf_kernel(const float* x, const float* y, int len, float gamma) {
    float sum = 0.0f;
    for (int i = 0; i < len; i++) {
        float diff = x[i] - y[i];
        sum += diff * diff;
    }
    return expf(-gamma * sum);
}

float svm_predict(const SVMModel* model, const float* x) {
    if (!model || !x) return 0.0f;
    
    float sum = 0.0f;
    for (int i = 0; i < model->n_support_vectors; i++) {
        const float* sv = &model->support_vectors[i * model->n_features];
        float k = (model->kernel == KERNEL_LINEAR)
                  ? linear_kernel(x, sv, model->n_features)
                  : rbf_kernel(x, sv, model->n_features, model->gamma);
        sum += model->coefficients[i] * k;
    }
    sum += model->bias;
    return sum;
}

void free_svm_model(SVMModel* model) {
    if (!model) return;
    
    if (model->support_vectors) {
        free(model->support_vectors);
        model->support_vectors = NULL;
    }
    if (model->coefficients) {
        free(model->coefficients);
        model->coefficients = NULL;
    }
    model->n_support_vectors = 0;
    model->n_features = 0;
}