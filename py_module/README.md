# Introduction

python module for seyond-lite-sdk
based on pybind11

# How to compile

## For Linux
```bash
pip install pybind11
make -j8
```

## For Windows
  
  ```bash
  pip install pybind11
  ```

  Get the include path by running
  ```bash
  python3 -m pybind11 --includes
  ```

  Add the CMAKE_PREFIX_PATH before find_package(pybind11) in CMakeLists.txt, for example:
  ```cmake
  set(CMAKE_PREFIX_PATH "C:/Python310/Lib/site-packages/pybind11")
  find_package(pybind11 REQUIRED)
  ```

  Then use CMake to generate the project and build it.


# How to use

```python
python3 demo.py
```


# How to build wheel package

```bash
pip install setuptools wheel pybind11
python3 setup.py bdist_wheel
```
