#!/bin/sh
# All host tests of the radio component.
set -e
DIR=$(cd "$(dirname "$0")" && pwd)
make -s -C "$DIR" test
