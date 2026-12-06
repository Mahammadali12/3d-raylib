#ifndef DEBUG_PRINT_H
#define DEBUG_PRINT_H

#include "body.h"

void Debug_PrintVector3(const char *label, Vector3 value);
void Debug_PrintQuaternion(const char *label, Quaternion value);
void Debug_PrintMatrix(const char *label, Matrix value);
void Debug_PrintBody(const char *label, const Body *body);

#endif
