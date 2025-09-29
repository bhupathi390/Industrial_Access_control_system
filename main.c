#include <stdio.h>
#include "motor.h"
#include "sensor.h"


typedef enum {
    STATE_IDLE,               // Wait for user input
    STATE_CHECK_PASSCODE,     // Validate entered code
    STATE_OPENING_DOOR,       // Motor running forward
    STATE_CLOSING_DOOR,       // Motor reversing (e.g., abort or error)
    STATE_DOOR_OPEN,          // Door fully open → safe to power on
    STATE_POWERING_ROOM,      // Enable main power relay
    STATE_TURN_ON_DESKTOP,    // Send signal to wake PC (e.g., GPIO or USB)
    STATE_ERROR,              // Handle faults (wrong code, power fail, etc.)
    STATE_EMERGENCY_STOP      // Critical stop → force close
} system_state_t;

typedef enum {
    EVT_NONE,
    EVT_PASSCODE_ENTERED,
    EVT_PASSCODE_CORRECT,
    EVT_PASSCODE_WRONG,
    EVT_DOOR_OPENED,          // From limit switch sensor
    EVT_DOOR_CLOSED,          // From limit switch
    EVT_MOTOR_STALL,          // From current sensor or timeout
    EVT_POWER_OK,             // From power monitor IC
    EVT_POWER_FAIL,
    EVT_EMERGENCY_BUTTON,     // Physical stop button
    EVT_DESKTOP_ON_ACK        // Optional: feedback from PC
} event_t;

void 
static system_state_t current_state = STATE_IDLE;

void fsm_update(event_t event) {
    system_state_t next_state = current_state;

    // --- TRANSITION LOGIC (Mealy-style decision) ---
    switch (current_state) {
        case STATE_IDLE:
            if (event == EVT_PASSCODE_ENTERED) 
                next_state = STATE_CHECK_PASSCODE;
            break;

        case STATE_CHECK_PASSCODE:
            if (event == EVT_PASSCODE_CORRECT)
                next_state = STATE_OPENING_DOOR;
            else if (event == EVT_PASSCODE_WRONG)
                next_state = STATE_ERROR;
            break;

        case STATE_OPENING_DOOR:
            if (event == EVT_DOOR_OPENED)
                next_state = STATE_DOOR_OPEN;
            else if (event == EVT_EMERGENCY_BUTTON || event == EVT_MOTOR_STALL)
                next_state = STATE_CLOSING_DOOR;
            break;

        case STATE_CLOSING_DOOR:
            if (event == EVT_DOOR_CLOSED)
                next_state = STATE_IDLE;  // or STATE_ERROR if aborted
            break;

        case STATE_DOOR_OPEN:
            next_state = STATE_POWERING_ROOM;  // auto-proceed
            break;

        case STATE_POWERING_ROOM:
            if (event == EVT_POWER_OK)
                next_state = STATE_TURN_ON_DESKTOP;
            else if (event == EVT_POWER_FAIL)
                next_state = STATE_ERROR;
            break;

        case STATE_TURN_ON_DESKTOP:
            // Optional: wait for ack, or just pulse GPIO
            next_state = STATE_IDLE;  // cycle complete
            break;

        case STATE_ERROR:
        case STATE_EMERGENCY_STOP:
            if (event == EVT_DOOR_CLOSED)
                next_state = STATE_IDLE;
            else
                next_state = STATE_CLOSING_DOOR; // ensure door closes
            break;
    }

    // --- STATE EXIT / ENTRY ACTIONS (Moore) ---
    if (next_state != current_state) {
        // Exit current state
        exit_state(current_state);
        // Enter new state
        current_state = next_state;
        enter_state(current_state);
    }
}

void enter_state(system_state_t state) {
    switch (state) {
        case STATE_OPENING_DOOR:
            motor_start(FORWARD);
            start_timer(DOOR_TIMEOUT_MS); // safety timeout
            break;

        case STATE_CLOSING_DOOR:
            motor_start(REVERSE);
            start_timer(DOOR_TIMEOUT_MS);
            break;

        case STATE_POWERING_ROOM:
            enable_main_power_relay(ON);
            start_timer(POWER_STABILIZE_MS); // wait 500ms
            break;

        case STATE_TURN_ON_DESKTOP:
            gpio_set(DESKTOP_WAKE_PIN, HIGH); // simulate power button
            delay_ms(100);
            gpio_set(DESKTOP_WAKE_PIN, LOW);
            break;

        case STATE_ERROR:
            buzzer_beep(ERROR_BEEP);
            led_set(RED, BLINK);
            // Motor already stopped in exit_state
            break;

        case STATE_IDLE:
            led_set(GREEN, SOLID);
            break;
    }
}

void exit_state(system_state_t state) {
    switch (state) {
        case STATE_OPENING_DOOR:
        case STATE_CLOSING_DOOR:
            motor_stop(); // always stop motor on exit
            stop_timer();
            break;
        case STATE_POWERING_ROOM:
            // Don't cut power abruptly – handled by error path only
            break;
    }
}

int main(void) {
    hw_init(); // GPIO, timers, UART, sensors

    while (1) {
        event_t ev = EVT_NONE;

        // Poll sensors/events
        if (keypad_has_input()) 
            ev = EVT_PASSCODE_ENTERED;

        if (door_open_sensor_triggered())
            ev = EVT_DOOR_OPENED;

        if (emergency_button_pressed())
            ev = EVT_EMERGENCY_BUTTON;

        if (power_monitor_ok())
            ev = EVT_POWER_OK;
        else if (power_monitor_fault())
            ev = EVT_POWER_FAIL;

        if (motor_current_too_high() || timer_expired(DOOR_TIMEOUT))
            ev = EVT_MOTOR_STALL;

        // Update FSM
        fsm_update(ev);

        // Keep watchdog alive
        feed_watchdog();

        // Small delay or sleep
        delay_ms(10);
    }
}