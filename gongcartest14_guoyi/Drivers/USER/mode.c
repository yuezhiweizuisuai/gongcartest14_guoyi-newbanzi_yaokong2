#include "mode.h"

void mode_direction_select(const KeyEvent *key_event)
{
	if(key_event->key == KEY_R_LEFT &&
			 key_event->type == KEY_EVENT_PRESSED)
	{
		direction=direction_left;
		mode1=0.0f;
		mode2=135.0f;
	}
	else if(key_event->key == KEY_R_RIGHT &&
			 key_event->type == KEY_EVENT_PRESSED)
	{
		direction=direction_right;
		mode1=0.0f;
		mode2=45.0f;
	}
}

void mode_safe_select(const KeyEvent *key_event)
{
	if(key_event->key == KEY_L_UP &&
			 key_event->type == KEY_EVENT_PRESSED)
		{
			safe=safe_up;
		}else if(key_event->key == KEY_L_DOWN &&
			 key_event->type == KEY_EVENT_PRESSED)
		{
			safe=safe_down;
		}
}
