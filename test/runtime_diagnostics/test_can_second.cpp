#include "mocks/CanTestLogger.h"
#include "../../src/src/CAN.h"
CAN* can_from_other_translation_unit() { return CAN::getInstance(); }
