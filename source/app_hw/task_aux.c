/**
 * @file task_aux.c
 * @brief Auxiliary GPIO outputs for headlights, horn, brake light.
 */

#include "task_aux.h"
#include "cyhal_gpio.h"
#include "cyhal_pwm.h"
#include "task_console.h"

static bool s_state[5] = { false, false, false, false, false };
static bool s_aux_initialized = false;

static const cyhal_gpio_t s_gpio_pins[] = {
    PIN_AUX_HEADLIGHTS,
    PIN_AUX_BRAKE_LIGHT,
};

static const char *s_names[5] = {
    "HEADLIGHTS",
    "HORN",
    "BRAKE_LIGHT",
    "REVERSE",
    "CHIRP",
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
        else if (chirp)
        {
            /* One-shot chirp: 3-tone ascending melody "boo... boo... boop!" */
            uint32_t freq1 = 1500u;
            uint32_t freq2 = 2000u;
            uint32_t freq3 = 2500u;
            uint32_t duty  = 5u; /* Quieter */

            /* Tone 1 */
            cyhal_pwm_set_period(&s_horn_pwm, 1000000000u / freq1, 0);
            cyhal_pwm_set_duty_cycle(&s_horn_pwm, duty, freq1);
            cyhal_pwm_start(&s_horn_pwm);
            vTaskDelay(pdMS_TO_TICKS(150));

            /* Tone 2 */
            cyhal_pwm_set_period(&s_horn_pwm, 1000000000u / freq2, 0);
            cyhal_pwm_set_duty_cycle(&s_horn_pwm, duty, freq2);
            cyhal_pwm_start(&s_horn_pwm);
            vTaskDelay(pdMS_TO_TICKS(150));

            /* Tone 3 */
            cyhal_pwm_set_period(&s_horn_pwm, 1000000000u / freq3, 0);
            cyhal_pwm_set_duty_cycle(&s_horn_pwm, duty, freq3);
            cyhal_pwm_start(&s_horn_pwm);
            vTaskDelay(pdMS_TO_TICKS(200));

            cyhal_pwm_stop(&s_horn_pwm);
            s_state[AUX_CHIRP] = false; /* Reset one-shot */
            vTaskDelay(pdMS_TO_TICKS(100));
        }
        else if (reverse)
        {
            /* Backup beep pattern — slightly lower frequency, slow cadence */
            uint32_t freq = 750u;       /* Lowered from 1 kHz */
            uint32_t duty = 5u;         /* 5% duty (quieter) */
            uint32_t period_ns = 1000000000u / freq;

            cyhal_pwm_set_period(&s_horn_pwm, period_ns, 0);
            cyhal_pwm_set_duty_cycle(&s_horn_pwm, duty, freq);

            if (beep_phase) {
                cyhal_pwm_start(&s_horn_pwm);
                beep_phase = false;
                vTaskDelay(pdMS_TO_TICKS(400)); /* ON duration */
            } else {
                cyhal_pwm_stop(&s_horn_pwm);
                beep_phase = true;
                vTaskDelay(pdMS_TO_TICKS(600)); /* OFF duration (longer delay) */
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
    /* Headlights and Brake light */
    cyhal_gpio_configure(PIN_AUX_HEADLIGHTS,  CYHAL_GPIO_DIR_OUTPUT, CYHAL_GPIO_DRIVE_STRONG);
    cyhal_gpio_write(PIN_AUX_HEADLIGHTS, 0);
    cyhal_gpio_configure(PIN_AUX_BRAKE_LIGHT, CYHAL_GPIO_DIR_OUTPUT, CYHAL_GPIO_DRIVE_STRONG);
    cyhal_gpio_write(PIN_AUX_BRAKE_LIGHT, 0);

    /* Horn PWM */
    cy_rslt_t rslt = cyhal_pwm_init(&s_horn_pwm, PIN_AUX_HORN, NULL);
    CY_ASSERT(CY_RSLT_SUCCESS == rslt);

    uint32_t period_ns = 1000000000u / HORN_PWM_FREQ_HZ;
    rslt = cyhal_pwm_set_period(&s_horn_pwm, period_ns, 0);
    CY_ASSERT(CY_RSLT_SUCCESS == rslt);
    cyhal_pwm_set_duty_cycle(&s_horn_pwm, HORN_PWM_DUTY_PCT, HORN_PWM_FREQ_HZ);
    cyhal_pwm_stop(&s_horn_pwm);

    for (int i = 0; i < 5; i++) {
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
    if ((int)output >= 5) return;
    if (output != AUX_CHIRP && s_state[(int)output] == on) return;
    s_state[(int)output] = on;

    /* GPIO outputs are handled here; Horn/Reverse/Chirp logic is handled by task_aux_worker */
    if (output == AUX_HEADLIGHTS) {
        cyhal_gpio_write(PIN_AUX_HEADLIGHTS, on ? 1u : 0u);
    } else if (output == AUX_BRAKE_LIGHT) {
        cyhal_gpio_write(PIN_AUX_BRAKE_LIGHT, on ? 1u : 0u);
    }
    
    if (output != AUX_CHIRP) {
        task_print_info("[AUX] %s -> %s", s_names[(int)output], on ? "ON" : "OFF");
    }
}

/*---------------------------------------------------------------------------*/
bool task_aux_get(aux_output_t output)
{
    if ((int)output >= 5) return false;
    return s_state[(int)output];
}


