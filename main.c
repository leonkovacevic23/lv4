
#include <math.h>
#include <stdio.h>

#include "sdkconfig.h"
#include "freertos/FreeRTOS.h"
#include "freertos/task.h"
#include "esp_log.h"
#include "esp_timer.h"
#include "driver/ledc.h"

#include "lab_adc.h"

static const char *TAG = "lab4";



#define NUM_SAMPLES 1000
#define NUM_BINS      16

#define HIST_MAX_STARS 40

static int s_samples[NUM_SAMPLES];


#define ADC_FULLSCALE_MV 2500.0
#define ADC_MAX_RAW      4095



#define PWM_GPIO          GPIO_NUM_8
#define PWM_FREQ_HZ       5000

#define PWM_DUTY_BITS     10
#define PWM_DUTY_RES      ((ledc_timer_bit_t)PWM_DUTY_BITS)
#define PWM_MAX_DUTY      ((1 << PWM_DUTY_BITS) - 1)
#define PWM_UPDATE_HZ     50    
#define PWM_UPDATE_PERIOD_US (1000000 / PWM_UPDATE_HZ)
#define PWM_SWEEP_STEPS   100   
#define PWM_STEP          (PWM_MAX_DUTY / PWM_SWEEP_STEPS)

static esp_timer_handle_t s_pwm_timer;
static volatile int s_pwm_duty = 0;
static volatile int s_pwm_dir = 1;

static void pwm_sweep_cb(void *arg)
{
    (void)arg;

    

    s_pwm_duty += s_pwm_dir * PWM_STEP;

    if (s_pwm_duty >= PWM_MAX_DUTY) {
        s_pwm_duty = PWM_MAX_DUTY;
        s_pwm_dir = -1;
    }

    if (s_pwm_duty <= 0) {
        s_pwm_duty = 0;
        s_pwm_dir = 1;
    }

    ledc_set_duty(LEDC_LOW_SPEED_MODE, LEDC_CHANNEL_0,
                  s_pwm_duty);

    ledc_update_duty(LEDC_LOW_SPEED_MODE, LEDC_CHANNEL_0);
}

static esp_err_t pwm_init_and_start(void)
{
    ledc_timer_config_t timer_cfg = {
        .speed_mode = LEDC_LOW_SPEED_MODE,
        .duty_resolution = PWM_DUTY_RES,
        .timer_num = LEDC_TIMER_0,
        .freq_hz = PWM_FREQ_HZ,
        .clk_cfg = LEDC_AUTO_CLK,
    };
    esp_err_t err = ledc_timer_config(&timer_cfg);
    if (err != ESP_OK) {
        ESP_LOGE(TAG, "ledc_timer_config failed: %s",
                 esp_err_to_name(err));
        return err;
    }

    ledc_channel_config_t chan_cfg = {
        .gpio_num = PWM_GPIO,
        .speed_mode = LEDC_LOW_SPEED_MODE,
        .channel = LEDC_CHANNEL_0,
        .intr_type = LEDC_INTR_DISABLE,
        .timer_sel = LEDC_TIMER_0,
        .duty = 0,
        .hpoint = 0,
    };
    err = ledc_channel_config(&chan_cfg);
    if (err != ESP_OK) {
        ESP_LOGE(TAG, "ledc_channel_config failed: %s",
                 esp_err_to_name(err));
        return err;
    }

    const esp_timer_create_args_t timer_args = {
        .callback = &pwm_sweep_cb,
        .name = "pwm_sweep",
    };
    err = esp_timer_create(&timer_args, &s_pwm_timer);
    if (err != ESP_OK) {
        ESP_LOGE(TAG, "esp_timer_create failed: %s",
                 esp_err_to_name(err));
        return err;
    }

    return esp_timer_start_periodic(s_pwm_timer,
                                    PWM_UPDATE_PERIOD_US);
}



void app_main(void)
{
    ESP_LOGI(TAG, "Ugradbeni racunalni sustavi -- Lab 4");

    ESP_ERROR_CHECK(lab_adc_init());

    

    int raw_min = ADC_MAX_RAW;
    int raw_max = 0;
    long sum = 0;

    for (int i = 0; i < NUM_SAMPLES; i++) {
        int raw = 0;
        ESP_ERROR_CHECK(lab_adc_read_raw(&raw));
        s_samples[i] = raw;
        sum += raw;
        if (raw < raw_min) {
            raw_min = raw;
        }
        if (raw > raw_max) {
            raw_max = raw;
        }
    }

    double mean = (double)sum / NUM_SAMPLES;

    

    double sd = 0.0;
    int bin_counts[NUM_BINS] = {0};
    double bin_width = (raw_max > raw_min)
        ? (double)(raw_max - raw_min) / NUM_BINS
        : 1.0;

    

    double variance_sum = 0.0;

    for (int i = 0; i < NUM_SAMPLES; i++) {
        double difference = s_samples[i] - mean;
        variance_sum += difference * difference;
    }

    sd = sqrt(variance_sum / NUM_SAMPLES);

    

    for (int i = 0; i < NUM_SAMPLES; i++) {
        int bin = (int)((s_samples[i] - raw_min) / bin_width);

        if (bin >= NUM_BINS) {
            bin = NUM_BINS - 1;
        }

        bin_counts[bin]++;
    }

    int max_count = 0;
    for (int b = 0; b < NUM_BINS; b++) {
        if (bin_counts[b] > max_count) {
            max_count = bin_counts[b];
        }
    }

    printf("Lab 4 -- ADC raw histogram "
           "(%d samples, %d bins, range %d..%d)\n",
           NUM_SAMPLES, NUM_BINS, raw_min, raw_max);
    for (int b = 0; b < NUM_BINS; b++) {
        double lo = raw_min + bin_width * b;
        double hi = lo + bin_width;
        int stars = bin_counts[b];
        if (max_count > HIST_MAX_STARS) {
            stars = (bin_counts[b] * HIST_MAX_STARS) / max_count;
        }
        printf("[%6.1f, %6.1f) | ", lo, hi);
        for (int s = 0; s < stars; s++) {
            putchar('#');
        }
        printf(" (%d)\n", bin_counts[b]);
    }

    ESP_LOGI(TAG, "LAB4 OK mean=%.1f sd=%.1f", mean, sd);

    

    double voltage_v = 0.0;

    double corrected_raw =
        (mean - CONFIG_LAB4_CAL_OFFSET) *
        (CONFIG_LAB4_CAL_GAIN_PPM / 1000000.0);

    voltage_v = corrected_raw *
        (ADC_FULLSCALE_MV / ADC_MAX_RAW) / 1000.0;

    ESP_LOGI(TAG, "LAB4 OK volt=%.3f", voltage_v);

    

    ESP_ERROR_CHECK(pwm_init_and_start());
    ESP_LOGI(TAG, "LAB4 OK pwm=running");

    int previous_dir = s_pwm_dir;

    for (;;) {
        vTaskDelay(pdMS_TO_TICKS(100));

        if (s_pwm_dir != previous_dir) {
            previous_dir = s_pwm_dir;
            ESP_LOGI(TAG, "LAB4 OK pwm_dir=%d", previous_dir);
        }
    }
}

