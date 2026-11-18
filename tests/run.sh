#!/bin/sh
# Host tests for the hardware-free code in main/flight_math.c (needs only gcc).
set -e
cd "$(dirname "$0")"
gcc -std=c11 -Wall -Wextra -Werror -Istubs -I../main -o /tmp/test_flight_math.$$ \
    test_flight_math.c ../main/flight_math.c -lm
/tmp/test_flight_math.$$
rm -f /tmp/test_flight_math.$$
