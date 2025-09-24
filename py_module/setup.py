from setuptools import setup, Extension
import pybind11
import os
import sys

pybind11_include = pybind11.get_include()

ext_modules = [
    Extension(
        'seyond_driver',
        ['bindings.cc'],
        include_dirs=[pybind11_include, '../'],
        language='c++',
        extra_compile_args=[],  # '-DENABLE_TRANSFORM'
        extra_link_args=[],     # '-lpthread'
    ),
]

setup(
    name='seyond_driver',
    version='0.1.0',
    author='Yuechao Gu',
    author_email='yuechao.gu@cn.seyond.com',
    description='Python bindings for Seyond Lidar Driver',
    ext_modules=ext_modules,
    zip_safe=False,
)
