#ifndef SVM_H
#define SVM_H

typedef enum {
    KERNEL_LINEAR,
    KERNEL_RBF
} KernelType;

typedef struct {
    int n_support_vectors;
    int n_features;
    float* support_vectors; // shape: [n_support_vectors * n_features]
    float* coefficients;    // shape: [n_support_vectors]
    float bias;
    KernelType kernel;
    float gamma; // solo para RBF
} SVMModel;

float svm_predict(const SVMModel* model, const float* x);
void free_svm_model(SVMModel* model);

#endif