#ifndef __MODE_H
#define __MODE_H

#include "key.h"

extern int direction;
extern int safe;
extern float mode1;
extern float mode2;
void mode_direction_select(const KeyEvent *key_event);
void mode_safe_select(const KeyEvent *key_event);

#endif
