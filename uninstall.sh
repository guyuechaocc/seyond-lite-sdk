#!/bin/bash
if [ -d "/usr/local/include/seyond" ]; then
    echo "Removing /usr/local/include/seyond"
    rm -rf /usr/local/include/seyond
else
    echo "/usr/local/include/seyond does not exist"
fi

if [ -d "/usr/local/lib/cmake/seyond" ]; then
    echo "Removing /usr/local/lib/cmake/seyond"
    rm -rf /usr/local/lib/cmake/seyond
else
    echo "/usr/local/lib/cmake/seyond does not exist"
fi
