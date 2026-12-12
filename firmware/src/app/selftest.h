#pragma once
#include <ArduinoJson.h>
class Board;
// Board-agnostic hardware check: I2C scan plus each sensor's presence and identity.
void runSelftest(Board& b, JsonObject out);
