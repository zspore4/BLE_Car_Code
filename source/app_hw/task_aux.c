/**
 * @file task_aux.c
 * @brief Auxiliary GPIO outputs for headlights, horn, brake light.
 */

#include "task_aux.h"
#include "cyhal_gpio.h"
#include "cyhal_pwm.h"
#include "task_console.h"

static bool s_state[6] = { false, false, false, false, false, false };
static bool s_aux_initialized = false;

static const cyhal_gpio_t s_gpio_pins[] = {
    PIN_AUX_HEADLIGHTS,
    PIN_AUX_BRAKE_LIGHT,
};

static const char *s_names[6] = {
    "HEADLIGHTS",
    "HORN",
    "BRAKE_LIGHT",
    "REVERSE",
    "CHIRP",
    "DISCONNECT_CHIRP",
};

static cyhal_pwm_t s_horn_pwm;

/*---------------------------------------------------------------------------*/
/* Background worker for horn/beep logic                                     */
/*---------------------------------------------------------------------------*/
static void task_aux_worker(void *param)
{
    (void)param;
    bool beep_phase = false;

    for (;;)
    {
        bool manual_horn = s_state[AUX_HORN];
        bool reverse     = s_state[AUX_REVERSE];
        bool chirp       = s_state[AUX_CHIRP];
        bool disc_chirp  = s_state[AUX_DISCONNECT_CHIRP];

        if (manual_horn)
        {
            /* Manual horn overrides everything — constant loud tone */
            uint32_t freq = HORN_PWM_FREQ_HZ;
            uint32_t duty = HORN_PWM_DUTY_PCT;
            uint32_t period_ns = 1000000000u / freq;
            
            cyhal_pwm_set_period(&s_horn_pwm, period_ns, 0);
            cyhal_pwm_set_duty_cycle(&s_horn_pwm, duty, freq);
            cyhal_pwm_start(&s_horn_pwm);
            
            vTaskDelay(pdMS_TO_TICKS(100));
        }
        else if (chirp || disc_chirp)
        {
            /* One-shot chirp: DSP-driven smooth frequency sweep.
             * Chirp = ascending (Connect), Disc_chirp = descending (Disconnect) */
            const uint32_t freq_a = 800u;
            const uint32_t freq_b = 2400u;
            const uint32_t duration_ms = 400u;
            const uint32_t sample_period_ms = 10u;
            const uint32_t num_steps = duration_ms / sample_period_ms;
            const uint32_t duty = 5u;

            uint32_t start_freq = chirp ? freq_a : freq_b;
            uint32_t end_freq   = chirp ? freq_b : freq_a;

            for (uint32_t i = 0; i <= num_steps; i++)
            {
                /* DSP: Linear interpolation of frequency */
                uint32_t freq;
                if (end_freq > start_freq)
                    freq = start_freq + ((end_freq - start_freq) * i) / num_steps;
                else
                    freq = start_freq - ((start_freq - end_freq) * i) / num_steps;

                uint32_t period_ns = 1000000000u / freq;
                cyhal_pwm_set_period(&s_horn_pwm, period_ns, 0);
                cyhal_pwm_set_duty_cycle(&s_horn_pwm, duty, freq);
                cyhal_pwm_start(&s_horn_pwm);
                vTaskDelay(pdMS_TO_TICKS(sample_period_ms));
            }

            cyhal_pwm_stop(&s_horn_pwm);
            s_state[AUX_CHIRP] = false;
            s_state[AUX_DISCONNECT_CHIRP] = false;
            vTaskDelay(pdMS_TO_TICKS(100));
        }
        else if (reverse)
        {
            /* Backup beep pattern — slightly lower frequency, slow cadence */
            uint32_t freq = 750u;
            uint32_t duty = 5u;
            uint32_t period_ns = 1000000000u / freq;

            cyhal_pwm_set_period(&s_horn_pwm, period_ns, 0);
            cyhal_pwm_set_duty_cycle(&s_horn_pwm, duty, freq);

            if (beep_phase) {
                cyhal_pwm_start(&s_horn_pwm);
                beep_phase = false;
                vTaskDelay(pdMS_TO_TICKS(400));
            } else {
                cyhal_pwm_stop(&s_horn_pwm);
                beep_phase = true;
                vTaskDelay(pdMS_TO_TICKS(600));
            }
        }
        else
        {
            /* Everything off */
            cyhal_pwm_stop(&s_horn_pwm);
            beep_phase = false;
            vTaskDelay(pdMS_TO_TICKS(100));
        }
    }
}

/*---------------------------------------------------------------------------*/
void task_aux_init(void)
{
    /* Headlights and Brake light (Active-Low) */
    cyhal_gpio_configure(PIN_AUX_HEADLIGHTS,  CYHAL_GPIO_DIR_OUTPUT, CYHAL_GPIO_DRIVE_STRONG);
    cyhal_gpio_write(PIN_AUX_HEADLIGHTS, 1); /* Start OFF */
    cyhal_gpio_configure(PIN_AUX_BRAKE_LIGHT, CYHAL_GPIO_DIR_OUTPUT, CYHAL_GPIO_DRIVE_STRONG);
    cyhal_gpio_write(PIN_AUX_BRAKE_LIGHT, 1); /* Start OFF */

    /* Horn PWM */
    cy_rslt_t rslt = cyhal_pwm_init(&s_horn_pwm, PIN_AUX_HORN, NULL);
    CY_ASSERT(CY_RSLT_SUCCESS == rslt);

    uint32_t period_ns = 1000000000u / HORN_PWM_FREQ_HZ;
    rslt = cyhal_pwm_set_period(&s_horn_pwm, period_ns, 0);
    CY_ASSERT(CY_RSLT_SUCCESS == rslt);
    cyhal_pwm_set_duty_cycle(&s_horn_pwm, HORN_PWM_DUTY_PCT, HORN_PWM_FREQ_HZ);
    cyhal_pwm_stop(&s_horn_pwm);

    for (int i = 0; i < 6; i++) {
        s_state[i] = false;
    }
    s_aux_initialized = true;

    /* Start the background beeper task */
    xTaskCreate(task_aux_worker, "Task_Aux_Work", 512, NULL, configMAX_PRIORITIES - 4, NULL);
}

/*---------------------------------------------------------------------------*/
void task_aux_set(aux_output_t output, bool on)
{
    if (!s_aux_initialized) return;
    if ((int)output >= 6) return;
    
    /* One-shots (Chirps) don't need state check as they reset themselves */
    if (output != AUX_CHIRP && output != AUX_DISCONNECT_CHIRP) {
        if (s_state[(int)output] == on) return;
    }
    s_state[(int)output] = on;

    /* GPIO outputs (Inverted logic: on=0, off=1) */
    if (output == AUX_HEADLIGHTS) {
        cyhal_gpio_write(PIN_AUX_HEADLIGHTS, on ? 0u : 1u);
    } else if (output == AUX_BRAKE_LIGHT) {
        cyhal_gpio_write(PIN_AUX_BRAKE_LIGHT, on ? 0u : 1u);
    }
    
    if (output != AUX_CHIRP && output != AUX_DISCONNECT_CHIRP) {
        task_print_info("[AUX] %s -> %s", s_names[(int)output], on ? "ON" : "OFF");
    }
}

/*---------------------------------------------------------------------------*/
bool task_aux_get(aux_output_t output)
{
    if ((int)output >= 6) return false;
    return s_state[(int)output];
}



