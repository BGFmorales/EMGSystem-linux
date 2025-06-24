
#include "MultiSVM.h"
#include "SVM.h"
#include <stdlib.h>

int multi_svm_predict(const MultiSVM* msvm, const float* x) {
    if (!msvm || !x || msvm->n_classes <= 0) {
        return -1; // Error
    }
    
    int best_class = 0;
    float best_score = svm_predict(&msvm->models[0], x);

    for (int i = 1; i < msvm->n_classes; i++) {
        float score = svm_predict(&msvm->models[i], x);
        if (score > best_score) {
            best_score = score;
            best_class = i;
        }
    }
    return best_class;
}

void free_multi_svm(MultiSVM* msvm) {
    if (!msvm) return;
    
    if (msvm->models) {
        for (int i = 0; i < msvm->n_classes; i++) {
            free_svm_model(&msvm->models[i]);
        }
        free(msvm->models);
        msvm->models = NULL;
    }
    msvm->n_classes = 0;
}