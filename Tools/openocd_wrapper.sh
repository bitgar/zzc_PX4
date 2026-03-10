#!/bin/bash
# Wrapper to filter out excessive OpenOCD warnings that break VS Code integration
/usr/bin/openocd "$@" 2>&1 | grep --line-buffered -v "Warn :"
