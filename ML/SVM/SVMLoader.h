#ifndef SVM_LOADER_H
#define SVM_LOADER_H

#include "SVM.h"
#include "MultiSVM.h"

SVMModel load_model_from_csv(const char* base_path, int class_id, int n_features);
MultiSVM load_multisvm_from_csv(const char* meta_path, const char* base_path);

#endif
