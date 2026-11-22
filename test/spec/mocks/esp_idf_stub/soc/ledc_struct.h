#pragma once

#include <stdint.h>

typedef struct {
    volatile uint32_t duty : 25;
} mock_ledc_duty_reg_t;

typedef struct {
    volatile uint32_t para_up : 1;
} mock_ledc_conf0_reg_t;

typedef struct {
    volatile uint32_t duty_start : 1;
} mock_ledc_conf1_reg_t;

typedef struct {
    mock_ledc_duty_reg_t duty;
    mock_ledc_conf0_reg_t conf0;
    mock_ledc_conf1_reg_t conf1;
} mock_ledc_channel_reg_t;

typedef struct {
    mock_ledc_channel_reg_t channel[6];
} mock_ledc_channel_group_reg_t;

typedef struct {
    mock_ledc_channel_group_reg_t channel_group[1];
} ledc_dev_t;

extern ledc_dev_t LEDC;