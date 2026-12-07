#pragma once
#include "custom_types.h"

// Keyboard, UDP gamepad and DDS retain the same application lifecycle.
int RunS10Application(types::RemoteCommandType command_type);
