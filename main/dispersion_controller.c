#include <stdio.h>
#include <stdlib.h>
#include <string.h>

#include "board_config.h"
#include "dispersion_controller.h"
#include "esp_err.h"
#include "freertos/FreeRTOS.h"
#include "freertos/queue.h"
#include "freertos/task.h"

// This module is the ESP32-side spreader controller. It translates high-level
// SALT/BRINE commands from the STM32 into DAC outputs and GPIO enables, while
// also measuring flow/RPM feedback and reporting that telemetry back upstream.
//
// Runtime layout (all started from dispersion_controller_start()):
//   on_rpm_pulse / on_flow_pulse  GPIO ISRs, count rising edges only
//   rpm_task       (prio 11)      every 1 s turns the RPM edge count into RPM
//   flow_task      (prio 11)      every 1 s turns the flow edge count into Hz
//   stm32_rx_task  (prio 8)       reads UART1 and runs one command per line
//   main_loop_task (prio 9)       every 150 ms writes the DACs, runs the
//                                 startup gate and sends a FLOW: frame
//
// Locking: pulse_mux guards the pulse counters, the DAC setpoints and the
// commanded percentages; feedback_mux guards the measured feedback snapshot.
// Both are spinlocks, so the critical sections are kept to a few assignments.

// Shared runtime state guarded by spinlocks for ISR/task safety.
static portMUX_TYPE pulse_mux = portMUX_INITIALIZER_UNLOCKED;

// Rising edges seen on RPM_PIN since rpm_task last ran; reset every period.
static volatile uint32_t rpm_pulse_count = 0;
static volatile float rpm_value = 0.0f;   // Last computed salt auger RPM

// Free-running count of flow-meter edges; flow_task takes deltas of it.
static volatile uint32_t flow_pulse_count = 0;
static volatile float flow_freq_hz = 0.0f; // Last measured flow-meter frequency

// Current analog setpoints. v1/dac1 drive the salt motor controller (GPIO25),
// v2/dac2 drive the brine pump controller (GPIO26). main_loop_task writes the
// DAC codes to the hardware; apply_percentages() is the only writer.
static volatile float v1 = 0.0f;
static volatile float v2 = 0.0f;
static volatile uint8_t dac1_val = 0;
static volatile uint8_t dac2_val = 0;

static dac_oneshot_handle_t dac1_handle = NULL;
static dac_oneshot_handle_t dac2_handle = NULL;
static QueueHandle_t uart_event_queue = NULL;

// Latest measured feedback, shared between the estimator tasks and the
// telemetry loop under feedback_mux.
typedef struct {
	float rpm;
	float flow_hz;
	uint32_t timestamp_ms;
} FeedbackData_t;

static volatile FeedbackData_t feedback = {0.0f, 0.0f, 0};
static portMUX_TYPE feedback_mux = portMUX_INITIALIZER_UNLOCKED;
static bool salt_thrower_active = false;          // Mirrors the thrower enable pin
static volatile float current_salt_percent = 0.0f;  // Last accepted SALT command (0-100)
static volatile float current_brine_percent = 0.0f; // Last accepted BRINE command (0-100)

// Startup gate. SALT/BRINE commands are refused until startup_check_completed
// is true. It becomes true when a STARTUP_CHECK finishes, when the STM32 sends
// STARTUP_BYPASS, or STARTUP_UNLOCK_TIMEOUT_MS after boot (see main_loop_task).
static volatile bool startup_check_completed = false;
static volatile bool startup_check_running = false;
static volatile TickType_t startup_check_started_tick = 0; // When STARTUP_CHECK began
static volatile TickType_t startup_gate_opened_tick = 0;   // Boot time, for the unlock timeout

static void send_stm32_line(const char *line);

// The external drivers and actuators are deliberately split across dedicated
// enable pins so the controller can independently gate agitator, thrower,
// relay, and vibration hardware during startup/test sequences.
static void configure_external_system_outputs(void)
{
	gpio_config_t output_cfg = {
		.pin_bit_mask = (1ULL << BRINE_AGITATOR_ENABLE_PIN) |
				(1ULL << SALT_THROWER_ENABLE_PIN) |
				(1ULL << SABERTOOTH_RELAY_PIN) |
				(1ULL << VIBRATION_MOTOR_ENABLE_PIN),
		.mode = GPIO_MODE_OUTPUT,
		.pull_up_en = GPIO_PULLUP_DISABLE,
		.pull_down_en = GPIO_PULLDOWN_DISABLE,
		.intr_type = GPIO_INTR_DISABLE,
	};
	gpio_config(&output_cfg);
}

// Drive the brine agitator enable output (active-high).
static void set_brine_agitator_active(bool active)
{
	gpio_set_level(BRINE_AGITATOR_ENABLE_PIN, active ? 1 : 0); // logic active-high
}

// Drive the salt thrower enable output (active-high).
static void set_salt_thrower_active(bool active)
{
	gpio_set_level(SALT_THROWER_ENABLE_PIN, active ? 1 : 0); // logic active-high
}

// Drive the relay that powers the Sabertooth drive controller. It is switched
// on at boot and only changed afterwards by the RELAY ON/OFF test commands.
static void set_sabertooth_relay_active(bool active)
{
	gpio_set_level(SABERTOOTH_RELAY_PIN, active ? 1 : 0);
}

// Drive the hopper vibration motor enable output (active-high).
static void set_vibration_motor_active(bool active)
{
	gpio_set_level(VIBRATION_MOTOR_ENABLE_PIN, active ? 1 : 0); // logic active-high
}

// Turn the salt thrower and the vibration motor on whenever salt is being
// dispensed (salt_percent > 0) and off at 0%. Only touches the pins when the
// state changes, so repeated SALT commands do not toggle anything.
static void update_salt_thrower_from_salt_percent(float salt_percent)
{
	bool should_enable = salt_percent > 0.0f;
	if (should_enable != salt_thrower_active) {
		salt_thrower_active = should_enable;
		set_salt_thrower_active(salt_thrower_active);
		set_vibration_motor_active(salt_thrower_active);
		printf("[CTRL] Salt thrower %s (salt=%.1f%%)\n", salt_thrower_active ? "ON" : "OFF", salt_percent);
	}
}

// Clamp helper used by output calibration functions.
static float clamp_voltage(float voltage)
{
	if (voltage < OUTPUT_VOLTAGE_MIN) {
		return OUTPUT_VOLTAGE_MIN;
	}
	if (voltage > OUTPUT_VOLTAGE_MAX) {
		return OUTPUT_VOLTAGE_MAX;
	}
	return voltage;
}

// Limit a commanded percentage to 0-100.
static float clamp_percent(float percent)
{
	if (percent < 0.0f) {
		return 0.0f;
	}
	if (percent > 100.0f) {
		return 100.0f;
	}
	return percent;
}

// Convert a target auger RPM to the salt motor control voltage using the bench
// calibration in board_config.h. The result never drops below
// OUTPUT_VOLTAGE_MIN, so a 0 RPM command still outputs about 1.65 V.
static float rpm_to_v1(float rpm)
{
	return clamp_voltage((rpm + RPM_TO_V1_OFFSET) / RPM_TO_V1_DIVISOR);
}

// Convert a target brine flow (pump controller units, FLOW_MIN-FLOW_MAX) to the
// brine pump control voltage using the bench calibration in board_config.h.
static float flow_to_v2(float flow)
{
	return clamp_voltage((flow + FLOW_TO_V2_OFFSET) / FLOW_TO_V2_DIVISOR);
}

// Convert a voltage (0-3.3 V) to an 8-bit DAC code (0-255).
static uint8_t volts_to_dac(float voltage)
{
	if (voltage < 0.0f) {
		voltage = 0.0f;
	}
	if (voltage > OUTPUT_VOLTAGE_MAX) {
		voltage = OUTPUT_VOLTAGE_MAX;
	}
	return (uint8_t)((voltage / OUTPUT_VOLTAGE_MAX) * DAC_OUTPUT_MAX_CODE);
}

// Applies independent SALT/BRINE percentages by mapping each one to target
// RPM/flow, then converting to analog DAC setpoints through calibration formulas.
static bool apply_percentages(float salt_percent, float brine_percent)
{
	if (!startup_check_completed) {
		// Refuse real dispensing commands until the startup gate is satisfied so
		// the mechanical system has a chance to prime safely first.
		printf("[CTRL] Ignored SALT/BRINE command until STARTUP_CHECK completes\n");
		send_stm32_line("STATUS:ERROR,STARTUP_REQUIRED\r\n");
		return false;
	}

	float bounded_salt = clamp_percent(salt_percent);
	float bounded_brine = clamp_percent(brine_percent);
	float rpm = (bounded_salt == 0.0f)
			? 0.0f
			: (RPM_MIN + (bounded_salt / 100.0f) * (RPM_MAX - RPM_MIN));
	float flow = (bounded_brine == 0.0f)
			 ? 0.0f
			 : (FLOW_MIN + (bounded_brine / 100.0f) * (FLOW_MAX - FLOW_MIN));

	float next_v1 = rpm_to_v1(rpm);
	float next_v2 = flow_to_v2(flow);
	uint8_t next_dac1 = volts_to_dac(next_v1);
	uint8_t next_dac2 = volts_to_dac(next_v2);

	taskENTER_CRITICAL(&pulse_mux);
	v1 = next_v1;
	v2 = next_v2;
	dac1_val = next_dac1;
	dac2_val = next_dac2;
	current_salt_percent = bounded_salt;
	current_brine_percent = bounded_brine;
	taskEXIT_CRITICAL(&pulse_mux);

	update_salt_thrower_from_salt_percent(bounded_salt);

	printf("Updated SALT %.1f%%, BRINE %.1f%% -> V1 = %.2f V, V2 = %.2f V\n",
		   bounded_salt, bounded_brine, next_v1, next_v2);
	return true;
}

// Apply the same percentage to salt and brine (used by PCT:<percent>).
static bool apply_percentage(float percent)
{
	return apply_percentages(percent, percent);
}

// Write one reply or telemetry line to the STM32. The caller includes "\r\n".
static void send_stm32_line(const char *line)
{
	if (!line) {
		return;
	}
	(void)uart_write_bytes(STM32_UART_NUM, line, strlen(line));
}

// Start the STARTUP_CHECK sequence: run the brine agitator for
// STARTUP_CHECK_DURATION_MS (180 s). main_loop_task ends it and replies
// STATUS:OK,STARTUP_CHECK_COMPLETE. A second request while running is ignored.
static void start_startup_check(void)
{
	if (startup_check_running) {
		printf("[CTRL] STARTUP_CHECK already running\n");
		send_stm32_line("STATUS:OK,STARTUP_CHECK_RUNNING\r\n");
		return;
	}

	startup_check_running = true;
	startup_check_completed = false;
	startup_check_started_tick = xTaskGetTickCount();
	set_brine_agitator_active(true);

	printf("[CTRL] STARTUP_CHECK accepted; agitating brine for %u ms\n", STARTUP_CHECK_DURATION_MS);
	send_stm32_line("STATUS:OK,STARTUP_CHECK_STARTED\r\n");
}

// Open the startup gate immediately and stop the agitator. The STM32 sends
// STARTUP_BYPASS once at boot, so in normal use the gate opens right away.
static void bypass_startup_check(void)
{
	startup_check_running = false;
	startup_check_completed = true;
	set_brine_agitator_active(false);
	printf("[CTRL] STARTUP_CHECK bypassed by STM command\n");
	send_stm32_line("STATUS:OK,STARTUP_CHECK_BYPASSED\r\n");
}

// Accepts commands (one per CR/LF-terminated line, case-sensitive):
// 1) PCT:<percent>                  same percent for salt and brine
// 2) SALT:<percent>,BRINE:<percent>
// 3) TEST SALT <percent>            salt only, brine 0
// 4) TEST BRINE <percent>           brine only, salt 0
// 5) STARTUP_CHECK                  run the 180 s agitation check
// 6) STARTUP_BYPASS
// 7) s / S (shortcut for STARTUP_BYPASS)
// 8) AGITATOR ON / AGITATOR OFF
// 9) THROWER ON  / THROWER OFF
// 10) RELAY ON / RELAY OFF          Sabertooth power relay
// 11) VIBRATION ON / VIBRATION OFF
// Commands 1-4 are refused with STATUS:ERROR,STARTUP_REQUIRED until the
// startup gate opens. Anything else gets STATUS:ERROR,BAD_CMD.
static void process_stm32_command(const char *line)
{
	if (!line || line[0] == '\0') {
		return;
	}

	float percent = 0.0f;
	float salt = 0.0f;
	float brine = 0.0f;

	// Keep command parsing explicit and line-oriented because this path is used
	// both by real upstream traffic and by manual bench-test commands.
	if (strcmp(line, "STARTUP_CHECK") == 0) {
		start_startup_check();
		return;
	}

	if (strcmp(line, "STARTUP_BYPASS") == 0) {
		bypass_startup_check();
		return;
	}

	if ((strcmp(line, "s") == 0) || (strcmp(line, "S") == 0)) {
		bypass_startup_check();
		return;
	}

	if (sscanf(line, "PCT:%f", &percent) == 1) {
		if (apply_percentage(percent)) {
			send_stm32_line("STATUS:OK\r\n");
		}
		return;
	}

	if (sscanf(line, "SALT:%f,BRINE:%f", &salt, &brine) == 2) {
		if (apply_percentages(salt, brine)) {
			send_stm32_line("STATUS:OK\r\n");
		}
		return;
	}

	if (sscanf(line, "TEST SALT %f", &salt) == 1) {
		if (apply_percentages(salt, 0.0f)) {
			send_stm32_line("STATUS:OK\r\n");
		}
		return;
	}

	if (sscanf(line, "TEST BRINE %f", &brine) == 1) {
		if (apply_percentages(0.0f, brine)) {
			send_stm32_line("STATUS:OK\r\n");
		}
		return;
	}

	if (strcmp(line, "AGITATOR ON") == 0) {
		set_brine_agitator_active(true);
		printf("[CTRL] Brine agitator forced ON via test command\n");
		send_stm32_line("STATUS:OK,AGITATOR:ON\r\n");
		return;
	}

	if (strcmp(line, "AGITATOR OFF") == 0) {
		set_brine_agitator_active(false);
		printf("[CTRL] Brine agitator forced OFF via test command\n");
		send_stm32_line("STATUS:OK,AGITATOR:OFF\r\n");
		return;
	}

	if (strcmp(line, "THROWER ON") == 0) {
		salt_thrower_active = true;
		set_salt_thrower_active(true);
		printf("[CTRL] Salt thrower forced ON via test command\n");
		send_stm32_line("STATUS:OK,THROWER:ON\r\n");
		return;
	}

	if (strcmp(line, "THROWER OFF") == 0) {
		salt_thrower_active = false;
		set_salt_thrower_active(false);
		printf("[CTRL] Salt thrower forced OFF via test command\n");
		send_stm32_line("STATUS:OK,THROWER:OFF\r\n");
		return;
	}

	if (strcmp(line, "RELAY ON") == 0) {
		set_sabertooth_relay_active(true);
		printf("[CTRL] Sabertooth relay forced ON via test command\n");
		send_stm32_line("STATUS:OK,RELAY:ON\r\n");
		return;
	}

	if (strcmp(line, "RELAY OFF") == 0) {
		set_sabertooth_relay_active(false);
		printf("[CTRL] Sabertooth relay forced OFF via test command\n");
		send_stm32_line("STATUS:OK,RELAY:OFF\r\n");
		return;
	}

	if (strcmp(line, "VIBRATION ON") == 0) {
		set_vibration_motor_active(true);
		printf("[CTRL] Vibration motor forced ON via test command\n");
		send_stm32_line("STATUS:OK,VIBRATION:ON\r\n");
		return;
	}

	if (strcmp(line, "VIBRATION OFF") == 0) {
		set_vibration_motor_active(false);
		printf("[CTRL] Vibration motor forced OFF via test command\n");
		send_stm32_line("STATUS:OK,VIBRATION:OFF\r\n");
		return;
	}

	printf("Invalid STM32 command: %s\n", line);
	send_stm32_line("STATUS:ERROR,BAD_CMD\r\n");
}

// Measures flow frequency by pulse delta in a fixed 1-second window.
// Blocks the calling task for FLOW_MEASUREMENT_WINDOW_MS. Because the window is
// 1 s, the edge count equals the frequency in Hz; anything under 1 Hz is
// reported as 0 to suppress noise when the pump is stopped.
static void measure_flow_frequency(void)
{
	uint32_t count_start;
	uint32_t count_end;

	portENTER_CRITICAL(&pulse_mux);
	count_start = flow_pulse_count;
	portEXIT_CRITICAL(&pulse_mux);

	vTaskDelay(pdMS_TO_TICKS(FLOW_MEASUREMENT_WINDOW_MS));

	portENTER_CRITICAL(&pulse_mux);
	count_end = flow_pulse_count;
	portEXIT_CRITICAL(&pulse_mux);

	uint32_t pulse_delta = count_end - count_start;
	float frequency_hz = (float)pulse_delta;

	if (frequency_hz < 1.0f) {
		frequency_hz = 0.0f;
	}

	portENTER_CRITICAL(&pulse_mux);
	flow_freq_hz = frequency_hz;
	portEXIT_CRITICAL(&pulse_mux);
}

// GPIO ISR for the salt auger encoder (RPM_PIN, rising edge). Kept in IRAM
// and limited to a counter increment so it is safe at high pulse rates.
static void IRAM_ATTR on_rpm_pulse(void *arg)
{
	(void)arg;
	portENTER_CRITICAL_ISR(&pulse_mux);
	rpm_pulse_count++;
	portEXIT_CRITICAL_ISR(&pulse_mux);
}

// GPIO ISR for the brine flow meter (FLOW_PIN, rising edge).
static void IRAM_ATTR on_flow_pulse(void *arg)
{
	(void)arg;
	portENTER_CRITICAL_ISR(&pulse_mux);
	flow_pulse_count++;
	portEXIT_CRITICAL_ISR(&pulse_mux);
}

// Periodic RPM estimator task. Every RPM_TASK_PERIOD_MS (1 s) it takes and
// clears the edge count, then RPM = pulses / PPR * 60. The 60 assumes the
// period is exactly one second; change both together.
static void rpm_task(void *arg)
{
	(void)arg;

	while (1) {
		vTaskDelay(pdMS_TO_TICKS(RPM_TASK_PERIOD_MS));

		uint32_t count_snapshot;
		portENTER_CRITICAL(&pulse_mux);
		count_snapshot = rpm_pulse_count;
		rpm_pulse_count = 0;
		rpm_value = (count_snapshot / PPR) * 60.0f;
		portEXIT_CRITICAL(&pulse_mux);

		portENTER_CRITICAL(&feedback_mux);
		feedback.rpm = rpm_value;
		feedback.timestamp_ms = xTaskGetTickCount() * portTICK_PERIOD_MS;
		portEXIT_CRITICAL(&feedback_mux);
	}
}

// Periodic flow estimator task. Each pass blocks for one measurement window
// inside measure_flow_frequency(), then publishes the result.
static void flow_task(void *arg)
{
	(void)arg;

	while (1) {
		measure_flow_frequency();

		portENTER_CRITICAL(&feedback_mux);
		feedback.flow_hz = flow_freq_hz;
		feedback.timestamp_ms = xTaskGetTickCount() * portTICK_PERIOD_MS;
		portEXIT_CRITICAL(&feedback_mux);
	}
}

// Line-oriented UART parser for incoming STM32 commands using event queue.
// Bytes are collected until CR or LF, then the line is handed to
// process_stm32_command(). A line longer than STM32_RX_LINE_BUFFER_LEN - 1 is
// dropped and STATUS:ERROR,OVERFLOW is sent. Other UART events (FIFO overflow,
// break) are ignored.
static void stm32_rx_task(void *arg)
{
	(void)arg;

	char line[STM32_RX_LINE_BUFFER_LEN];
	size_t index = 0;
	uart_event_t event = {0};
	uint8_t *dtmp = (uint8_t *)malloc(1024);

	while (1) {
		if (xQueueReceive(uart_event_queue, (void *)&event, portMAX_DELAY)) {
			switch (event.type) {
			case UART_DATA:
				// Reassemble complete newline-delimited commands before handing
				// them to the command parser so partial UART reads stay harmless.
				// Read available bytes
				int len = uart_read_bytes(STM32_UART_NUM, dtmp, event.size, 0);
				for (int i = 0; i < len; i++) {
					uint8_t byte = dtmp[i];

					if (byte == '\r' || byte == '\n') {
						if (index > 0) {
							line[index] = '\0';
							process_stm32_command(line);
							index = 0;
						}
					} else if (index < (sizeof(line) - 1)) {
						line[index++] = (char)byte;
					} else {
						index = 0;
						send_stm32_line("STATUS:ERROR,OVERFLOW\r\n");
					}
				}
				break;
			default:
				break;
			}
		}
	}
	free(dtmp);
}

// Main control/telemetry loop:
// - pushes DAC outputs
// - reads latest feedback snapshot
// - sends FLOW:SALT,BRINE,RPM telemetry to STM32
// - ends a finished STARTUP_CHECK and applies the startup unlock timeout
// Runs every MAIN_LOOP_PERIOD_MS (150 ms), which sets the FLOW: frame rate.
static void main_loop_task(void *arg)
{
	(void)arg;

	while (1) {
		uint8_t out_dac1;
		uint8_t out_dac2;
		float out_v1;
		float out_v2;
		float cmd_salt_percent;
		float cmd_brine_percent;

		portENTER_CRITICAL(&pulse_mux);
		out_dac1 = dac1_val;
		out_dac2 = dac2_val;
		out_v1 = v1;
		out_v2 = v2;
		cmd_salt_percent = current_salt_percent;
		cmd_brine_percent = current_brine_percent;
		portEXIT_CRITICAL(&pulse_mux);

		if (dac1_handle != NULL) {
			(void)dac_oneshot_output_voltage(dac1_handle, out_dac1);
		}
		if (dac2_handle != NULL) {
			(void)dac_oneshot_output_voltage(dac2_handle, out_dac2);
		}

		if (startup_check_running) {
			TickType_t now_ticks = xTaskGetTickCount();
			uint32_t elapsed_ms = (uint32_t)((now_ticks - startup_check_started_tick) * portTICK_PERIOD_MS);
			if (elapsed_ms >= STARTUP_CHECK_DURATION_MS) {
				startup_check_running = false;
				startup_check_completed = true;
				set_brine_agitator_active(false);
				printf("[CTRL] STARTUP_CHECK complete after %lu ms\n", (unsigned long)elapsed_ms);
				send_stm32_line("STATUS:OK,STARTUP_CHECK_COMPLETE\r\n");
			}
		} else if (!startup_check_completed) {
			// The timeout path is a safety valve for development and recovery: if
			// the startup procedure is never explicitly completed, command gating
			// eventually opens so the system does not stay permanently locked out.
			TickType_t now_ticks = xTaskGetTickCount();
			uint32_t gate_elapsed_ms = (uint32_t)((now_ticks - startup_gate_opened_tick) * portTICK_PERIOD_MS);
			if (gate_elapsed_ms >= STARTUP_UNLOCK_TIMEOUT_MS) {
				startup_check_completed = true;
				set_brine_agitator_active(false);
				printf("[CTRL] Startup gate timed out after %lu ms; enabling commands\n", (unsigned long)gate_elapsed_ms);
				send_stm32_line("STATUS:OK,STARTUP_TIMEOUT_UNLOCK\r\n");
			}
		}

		float fb_rpm;
		float fb_flow_hz;
		portENTER_CRITICAL(&feedback_mux);
		fb_rpm = feedback.rpm;
		fb_flow_hz = feedback.flow_hz;
		portEXIT_CRITICAL(&feedback_mux);

		// Flow meter: 86 Hz per L/min. Salt has no flow sensor, so its mL/min
		// figure is an estimate derived from brine (brine / 9).
		float flow_lpm = (fb_flow_hz > 0.0f) ? (fb_flow_hz / FLOW_HZ_TO_LPM_DIVISOR) : 0.0f;
		float flow_mlmin = flow_lpm * LPM_TO_MLMIN_FACTOR;
		uint16_t brine_mlmin = (flow_mlmin > 0.0f) ? (uint16_t)flow_mlmin : 0;
		uint16_t salt_mlmin = brine_mlmin / SALT_FROM_BRINE_DIVISOR;

		printf("DAC25 = %.2f V, DAC26 = %.2f V | Freq = %.1f Hz | Flow = %.2f L/min | RPM = %.1f\n",
			   out_v1, out_v2, fb_flow_hz, flow_lpm, fb_rpm);

		char flow_msg[STM32_TX_FLOW_MSG_BUFFER_LEN];
		// Report both measured output and commanded percentages so the STM32 can
		// compare intent versus observed spreader behavior in one frame.
		snprintf(flow_msg, sizeof(flow_msg),
			 "FLOW:SALT:%u,BRINE:%u,RPM:%.1f,LPM:%.2f,HZ:%.1f,CMD_SALT:%.1f,CMD_BRINE:%.1f\r\n",
			 salt_mlmin, brine_mlmin, fb_rpm, flow_lpm, fb_flow_hz, cmd_salt_percent, cmd_brine_percent);
		send_stm32_line(flow_msg);

		vTaskDelay(pdMS_TO_TICKS(MAIN_LOOP_PERIOD_MS));
	}
}

// Bring up the DACs, the STM32 UART, the RPM and flow inputs and the enable
// outputs, set safe outputs (relay on, everything else off, 0% setpoints),
// send STATUS:OK, then start the four runtime tasks. Never returns: the
// calling task (app_main) just idles afterwards.
void dispersion_controller_start(void)
{
	// Bring up analog outputs first, then UART and GPIO/interrupt inputs.
	vTaskDelay(pdMS_TO_TICKS(BOARD_STARTUP_DELAY_MS));

	dac_oneshot_config_t dac1_cfg = {
		.chan_id = DAC1_CHANNEL,
	};
	dac_oneshot_config_t dac2_cfg = {
		.chan_id = DAC2_CHANNEL,
	};
	ESP_ERROR_CHECK(dac_oneshot_new_channel(&dac1_cfg, &dac1_handle));
	vTaskDelay(pdMS_TO_TICKS(DAC_CHANNEL_INIT_DELAY_MS));
	ESP_ERROR_CHECK(dac_oneshot_new_channel(&dac2_cfg, &dac2_handle));
	vTaskDelay(pdMS_TO_TICKS(DAC_CHANNEL_INIT_DELAY_MS));

	uart_config_t uart_cfg = {
		.baud_rate = STM32_UART_BAUD,
		.data_bits = UART_DATA_8_BITS,
		.parity = UART_PARITY_DISABLE,
		.stop_bits = UART_STOP_BITS_1,
		.flow_ctrl = UART_HW_FLOWCTRL_DISABLE,
		.source_clk = UART_SCLK_APB,
	};
	uart_driver_install(STM32_UART_NUM, STM32_UART_RX_BUF_SIZE, 0, STM32_UART_EVENT_QUEUE_LEN, &uart_event_queue, 0);
	uart_param_config(STM32_UART_NUM, &uart_cfg);
	uart_set_pin(STM32_UART_NUM, STM32_UART_TX_PIN, STM32_UART_RX_PIN, UART_PIN_NO_CHANGE, UART_PIN_NO_CHANGE);

	gpio_config_t flow_cfg = {
		.pin_bit_mask = (1ULL << FLOW_PIN),
		.mode = GPIO_MODE_INPUT,
		.pull_up_en = GPIO_PULLUP_DISABLE,
		.pull_down_en = GPIO_PULLDOWN_DISABLE,
		.intr_type = GPIO_INTR_POSEDGE,
	};
	gpio_config(&flow_cfg);

	gpio_config_t rpm_cfg = {
		.pin_bit_mask = (1ULL << RPM_PIN),
		.mode = GPIO_MODE_INPUT,
		.pull_up_en = GPIO_PULLUP_ENABLE,
		.pull_down_en = GPIO_PULLDOWN_DISABLE,
		.intr_type = GPIO_INTR_POSEDGE,
	};
	gpio_config(&rpm_cfg);

	gpio_install_isr_service(0);
	gpio_isr_handler_add(RPM_PIN, on_rpm_pulse, NULL);
	gpio_isr_handler_add(FLOW_PIN, on_flow_pulse, NULL);

	configure_external_system_outputs();
	set_sabertooth_relay_active(true);
	set_brine_agitator_active(false);
	set_salt_thrower_active(false);
	set_vibration_motor_active(false);
	printf("[CTRL] Brine agitator OFF at boot; waiting for explicit STM command\n");
 
	startup_gate_opened_tick = xTaskGetTickCount();

	// apply_percentages() refuses to run while the gate is closed, so open it
	// briefly to load the 0% setpoints, then close it again.
	startup_check_completed = true;
	(void)apply_percentage(0.0f);
	startup_check_completed = false;
	send_stm32_line("STATUS:OK\r\n");

	// Start runtime workers.
	xTaskCreate(rpm_task, "rpm_task", RPM_TASK_STACK_SIZE, NULL, 11, NULL);
	xTaskCreate(flow_task, "flow_task", FLOW_TASK_STACK_SIZE, NULL, 11, NULL);
	xTaskCreate(stm32_rx_task, "stm32_rx_task", STM32_RX_TASK_STACK_SIZE, NULL, 8, NULL);
	xTaskCreate(main_loop_task, "main_loop_task", MAIN_LOOP_TASK_STACK_SIZE, NULL, 9, NULL);

	printf("[CTRL] Dispersion controller started\n");

	while (1) {
		vTaskDelay(pdMS_TO_TICKS(1000));
	}
}
