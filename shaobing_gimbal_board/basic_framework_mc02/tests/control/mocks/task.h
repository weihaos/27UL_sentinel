#pragma once
#define taskENTER_CRITICAL() __disable_irq()
#define taskEXIT_CRITICAL() __set_PRIMASK(0)
