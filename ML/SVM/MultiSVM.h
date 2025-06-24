
#ifndef MULTI_SVM_H
#define MULTI_SVM_H

#include "SVM.h"

typedef struct {
    int n_classes;
    SVMModel* models; // array of n_classes models (One-vs-All)
} MultiSVM;

int multi_svm_predict(const MultiSVM* msvm, const float* x);
void free_multi_svm(MultiSVM* msvm);

#endif