/**********************************************************************************************************************
Copyright (c) 2025 Seyond
All rights reserved

By downloading, copying, installing or using the software you agree to this license. If you do not agree to this
license, do not download, install, copy or use the software.

License Agreement
For Seyond LiDAR SDK Library
(2-clause BSD License)

Redistribution and use in source and binary forms, with or without modification, are permitted provided that the
following conditions are met:

1. Redistributions of source code must retain the above copyright notice, this list of conditions and the following
disclaimer.

2. Redistributions in binary form must reproduce the above copyright notice, this list of conditions and the following
disclaimer in the documentation and/or other materials provided with the distribution.

THIS SOFTWARE IS PROVIDED BY THE COPYRIGHT HOLDERS AND CONTRIBUTORS "AS IS" AND ANY EXPRESS OR IMPLIED WARRANTIES,
INCLUDING, BUT NOT LIMITED TO, THE IMPLIED WARRANTIES OF MERCHANTABILITY AND FITNESS FOR A PARTICULAR PURPOSE ARE
DISCLAIMED. IN NO EVENT SHALL THE COPYRIGHT OWNER OR CONTRIBUTORS BE LIABLE FOR ANY DIRECT, INDIRECT, INCIDENTAL,
SPECIAL, EXEMPLARY, OR CONSEQUENTIAL DAMAGES (INCLUDING, BUT NOT LIMITED TO, PROCUREMENT OF SUBSTITUTE GOODS OR
SERVICES; LOSS OF USE, DATA, OR PROFITS; OR BUSINESS INTERRUPTION) HOWEVER CAUSED AND ON ANY THEORY OF LIABILITY,
WHETHER IN CONTRACT, STRICT LIABILITY, OR TORT (INCLUDING NEGLIGENCE OR OTHERWISE) ARISING IN ANY WAY OUT OF THE
USE OF THIS SOFTWARE, EVEN IF ADVISED OF THE POSSIBILITY OF SUCH DAMAGE.
**********************************************************************************************************************/

#pragma once
#include <stdio.h>
#include "cuda_runtime_api.h"

#define cudaSafeCall(expr, return_code)                                     \
  {                                                                         \
    auto err = expr;                                                        \
    if (cudaSuccess != err) {                                               \
      printf("Error: %s\tfile(%s):%d\n", cudaGetErrorString(err), __FILE__, \
             __LINE__);                                                     \
      return int(return_code);                                              \
    }                                                                       \
  }

#define cudaSafeMalloc(gpu, size, ...)         \
  if (cudaMalloc(&gpu, size) != cudaSuccess) { \
    printf("%s cudaMalloc failed", #gpu);      \
    return __VA_ARGS__;                        \
  }

#define cudaSafeFree(gpu) if (gpu) cudaFree(gpu);

#define CUDACheck(func)                                                \
  {                                                                    \
    cudaError_t err = func;                                            \
    if (err != cudaSuccess) {                                          \
      printf("[%s:%d] CudaCheck Failed, error code (%s)!\n", __FILE__, \
             __LINE__, cudaGetErrorString(err));                       \
      exit(EXIT_FAILURE);                                              \
    }                                                                  \
  }

#define CUDAFreeWithLog(ptr)                                            \
  {                                                                     \
    cudaError_t err = cudaFree(ptr);                                    \
    if (err != cudaSuccess) {                                           \
      printf("[%s:%d]%s CudaFree Failed, error code (%s)!\n", __FILE__, \
             __LINE__, #ptr, cudaGetErrorString(err));                  \
      exit(EXIT_FAILURE);                                               \
    }                                                                   \
  }

#define CUDAMemcpy(dst, src, count, kind, ...)                          \
  {                                                                     \
    cudaError_t err = cudaMemcpy(dst, src, count, kind);                \
    if (err != cudaSuccess) {                                           \
      printf("[%s:%d] CudaMemcpy Failed, error code (%s)!\n", __FILE__, \
             __LINE__, cudaGetErrorString(err));                        \
      return __VA_ARGS__;                                               \
    }                                                                   \
  }
