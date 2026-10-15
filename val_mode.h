#pragma once
#include <Arduino.h>

// State VAL (ST_VAL): bench RF validation of a closed buoy, see val_mode.cpp.
// Server address from conf.txt: VAL_SERVER=<PC IP>, VAL_PORT=<port> (default 8088).
extern String valServer;
extern int valPort;

// Runs the whole validation session and never returns: it ends in a deep sleep
// into the state the PC asks for, or into the state prepare_buoy stored.
void runValidationMode();
