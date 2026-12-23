#ifndef __KEY_H
#define __KEY_H

#include <stdbool.h>
#include "main.h"

typedef enum {
	KEY_L_LEFT = 0,
	KEY_L_DOWN,
	KEY_L_RIGHT,
	KEY_L_CENTER,
	KEY_L_UP,
	KEY_R_CENTER,
	KEY_R_LEFT,
	KEY_R_RIGHT,
	KEY_R_DOWN,
	KEY_R_UP,
	KEY_COUNT
} KeyId;

typedef enum {
	KEY_EVENT_PRESSED = 0,
	KEY_EVENT_RELEASED
} KeyEventType;

typedef struct {
	KeyId key;
	KeyEventType type;
} KeyEvent;

void Key_Init(void);
void Key_Scan(void);
bool Key_GetEvent(KeyEvent *event);
const char *Key_GetName(KeyId key);

#endif

