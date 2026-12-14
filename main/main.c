#include "dispersion_controller.h"

// ESP-IDF entry point, called once by the FreeRTOS startup code after the
// scheduler is running. dispersion_controller_start() never returns.
void app_main(void)
{
	// Keep the ESP-IDF entrypoint tiny so the real controller lifecycle stays in
	// one place and can be reused/tested as a normal module.
	dispersion_controller_start();
}
