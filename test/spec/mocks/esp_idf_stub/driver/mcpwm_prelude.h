/* Host stub for the ESP-IDF MCPWM prelude driver. */
#pragma once

#include <stdbool.h>
#include <stdint.h>

#include "esp_err.h"

typedef void *mcpwm_timer_handle_t;
typedef void *mcpwm_oper_handle_t;
typedef void *mcpwm_cmpr_handle_t;
typedef void *mcpwm_gen_handle_t;

typedef enum {
    MCPWM_TIMER_CLK_SRC_DEFAULT = 0,
} mcpwm_timer_clk_src_t;

typedef enum {
    MCPWM_TIMER_COUNT_MODE_UP = 0,
} mcpwm_timer_count_mode_t;

typedef enum {
    MCPWM_TIMER_DIRECTION_UP = 0,
} mcpwm_timer_direction_t;

typedef enum {
    MCPWM_TIMER_EVENT_EMPTY = 0,
} mcpwm_timer_event_t;

typedef enum {
    MCPWM_TIMER_STOP_EMPTY = 0,
    MCPWM_TIMER_START_NO_STOP = 1,
} mcpwm_timer_start_stop_cmd_t;

typedef enum {
    MCPWM_GEN_ACTION_HIGH = 0,
    MCPWM_GEN_ACTION_LOW = 1,
} mcpwm_generator_action_t;

#define MCPWM_GEN_TIMER_EVENT_ACTION(dir, event, action) \
    (0)

#define MCPWM_GEN_COMPARE_EVENT_ACTION(dir, cmp, action) \
    (0)

typedef struct {
    int group_id;
    mcpwm_timer_clk_src_t clk_src;
    uint32_t resolution_hz;
    uint32_t period_ticks;
    mcpwm_timer_count_mode_t count_mode;
} mcpwm_timer_config_t;

typedef struct {
    int group_id;
} mcpwm_operator_config_t;

typedef struct {
    struct {
        bool update_cmp_on_tez;
    } flags;
} mcpwm_comparator_config_t;

typedef struct {
    int gen_gpio_num;
} mcpwm_generator_config_t;

esp_err_t mcpwm_new_timer(const mcpwm_timer_config_t *config,
                          mcpwm_timer_handle_t *ret_timer);
esp_err_t mcpwm_del_timer(mcpwm_timer_handle_t timer);
esp_err_t mcpwm_timer_enable(mcpwm_timer_handle_t timer);
esp_err_t mcpwm_timer_disable(mcpwm_timer_handle_t timer);
esp_err_t mcpwm_timer_start_stop(mcpwm_timer_handle_t timer,
                                mcpwm_timer_start_stop_cmd_t command);
esp_err_t mcpwm_new_operator(const mcpwm_operator_config_t *config,
                            mcpwm_oper_handle_t *ret_oper);
esp_err_t mcpwm_del_operator(mcpwm_oper_handle_t oper);
esp_err_t mcpwm_operator_connect_timer(mcpwm_oper_handle_t oper,
                                       mcpwm_timer_handle_t timer);
esp_err_t mcpwm_new_comparator(mcpwm_oper_handle_t oper,
                               const mcpwm_comparator_config_t *config,
                               mcpwm_cmpr_handle_t *ret_cmpr);
esp_err_t mcpwm_del_comparator(mcpwm_cmpr_handle_t cmpr);
esp_err_t mcpwm_comparator_set_compare_value(mcpwm_cmpr_handle_t cmpr,
                                             uint32_t cmp_ticks);
esp_err_t mcpwm_new_generator(mcpwm_oper_handle_t oper,
                              const mcpwm_generator_config_t *config,
                              mcpwm_gen_handle_t *ret_gen);
esp_err_t mcpwm_del_generator(mcpwm_gen_handle_t gen);
esp_err_t mcpwm_generator_set_action_on_timer_event(
    mcpwm_gen_handle_t gen, int action);
esp_err_t mcpwm_generator_set_action_on_compare_event(
    mcpwm_gen_handle_t gen, int action);
esp_err_t mcpwm_generator_set_force_level(mcpwm_gen_handle_t gen,
                                          int level, bool hold_on);
