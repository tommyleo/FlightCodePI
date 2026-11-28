#include "config_protocol.h"
#include "telemetry_text.h"
#include "am32_passthrough.h"

#include <math.h>
#include <stdio.h>
#include <string.h>

#include "battery_voltage.h"
#include "esc_controller.h"
#include "flight_log.h"
#include "flight_settings.h"
#include "msp_displayport.h"
#include "vtx_tramp.h"
#include "pico/bootrom.h"
#include "hardware/watchdog.h"
#include "pico/stdlib.h"

#define CONFIG_LINE_LENGTH 192u
#define CONFIG_CLIENT_TIMEOUT_US 3000000u
#define MOTOR_TEST_TIMEOUT_US 1000000u
#define DFU_DELAY_US 250000u

static char input_line[CONFIG_LINE_LENGTH];
static size_t input_length;
static bool client_active;
static uint32_t last_client_activity_us;
static bool motor_test_enabled;
static bool pid_simulation_enabled;
static uint8_t motor_test_percent[4];
static uint32_t last_motor_test_us;
static bool dfu_pending;
static uint32_t dfu_at_us;
static bool reboot_pending;
static uint32_t reboot_at_us;

static bool arm_mode_active(const sbus_frame_t *receiver)
{
    const flight_settings_t *settings = flight_settings_get();
    return receiver->signal_valid && settings->arm_channel < SBUS_CHANNEL_COUNT &&
           receiver->channel_us[settings->arm_channel] >= settings->arm_min_us &&
           receiver->channel_us[settings->arm_channel] <= settings->arm_max_us;
}

static size_t am32_stdio_write(const uint8_t *data, size_t length)
{
    for (size_t i = 0U; i < length; ++i) putchar_raw(data[i]);
    return length;
}

#define BACKUP_REPLY printf
#define BACKUP_FAMILY "FlightCodePI"
#define BACKUP_BOARD "PICO2_W"
#define BACKUP_NOW_US time_us_32
#include "settings_backup_protocol.h"

static void send_pids(void)
{
    const flight_settings_t *settings = flight_settings_get();
    printf("@CFG PIDS %lu %lu %lu %lu %lu %lu %lu %lu %lu %u\n",
           (unsigned long)settings->roll.kp, (unsigned long)settings->roll.ki,
           (unsigned long)settings->roll.kd, (unsigned long)settings->pitch.kp,
           (unsigned long)settings->pitch.ki, (unsigned long)settings->pitch.kd,
           (unsigned long)settings->yaw.kp, (unsigned long)settings->yaw.ki,
           (unsigned long)settings->yaw.kd,
           flight_settings_are_saved() ? 1u : 0u);
}

static void send_motor_protocol(void)
{
    printf("@CFG MOTOR_PROTOCOL DSHOT%u %u\n",
           flight_settings_get()->dshot_rate_kbps,
           flight_settings_are_saved() ? 1u : 0u);
}

static void send_main_loop(void)
{
    printf("@CFG MAIN_LOOP %lu %lu %u\n",
           (unsigned long)flight_settings_get()->main_loop_hz,
           (unsigned long)flight_settings_get()->gyro_rate_hz,
           flight_settings_are_saved() ? 1u : 0u);
    printf("@CFG GYRO_RATES 8000\n");
    printf("@CFG GYRO_RATE %lu\n",
           (unsigned long)imu_get_gyro_rate_hz());
}

static void send_vbat_multiplier(void)
{
    printf("@CFG VBAT_MULTIPLIER %.3f %u\n",
           flight_settings_get()->vbat_multiplier,
           flight_settings_are_saved() ? 1u : 0u);
}

static void send_board_alignment(void)
{
    const flight_settings_t *settings = flight_settings_get();
    printf("@CFG BOARD_ALIGNMENT %.2f %.2f %.2f %u\n",
           settings->board_roll_deg,
           settings->board_pitch_deg,
           settings->board_yaw_deg,
           flight_settings_are_saved() ? 1u : 0u);
}

static void send_motor_direction(void)
{
    printf("@CFG MOTOR_DIRECTION %s %u\n",
           flight_settings_get()->motor_direction_reversed != 0u
               ? "REVERSED" : "NORMAL",
           flight_settings_are_saved() ? 1u : 0u);
}

static void send_motor_idle(void)
{
    printf("@CFG MOTOR_IDLE %.2f %u\n",
           flight_settings_get()->motor_idle_percent,
           flight_settings_are_saved() ? 1u : 0u);
}

static void send_rates(void)
{
    const flight_settings_t *settings = flight_settings_get();
    printf("@CFG RATES %.1f %.1f %.1f %.3f %u\n",
           settings->roll_rate_dps,
           settings->pitch_rate_dps,
           settings->yaw_rate_dps,
           settings->rate_expo,
           flight_settings_are_saved() ? 1u : 0u);
}

static void send_feedforward(void)
{
    const flight_settings_t *settings = flight_settings_get();
    printf("@CFG FEEDFORWARD %lu %lu %lu %u\n",
           (unsigned long)settings->roll_feedforward,
           (unsigned long)settings->pitch_feedforward,
           (unsigned long)settings->yaw_feedforward,
           flight_settings_are_saved() ? 1u : 0u);
}

static void send_tpa(void)
{
    const flight_settings_t *settings = flight_settings_get();
    printf("@CFG TPA %.3f %.1f %u\n",
           settings->tpa_attenuation,
           settings->tpa_breakpoint_percent,
           flight_settings_are_saved() ? 1u : 0u);
}

static void send_filters(void)
{
    const flight_settings_t *settings = flight_settings_get();
    printf("@CFG FILTERS %.1f %.1f %.1f %u\n",
           settings->gyro_lpf_hz,
           settings->dterm_lpf_hz,
           settings->dynamic_d_boost_percent,
           flight_settings_are_saved() ? 1u : 0u);
}

static void send_receiver_config(void)
{
    const flight_settings_t *settings = flight_settings_get();
    printf("@CFG RECEIVER_CONFIG %s UART%lu %s %lu %lu %lu %lu %lu %lu %u\n",
           settings->receiver_protocol == RECEIVER_PROTOCOL_CRSF
               ? "ELRS" : "SBUS",
           (unsigned long)settings->receiver_uart,
           settings->receiver_channel_order == RECEIVER_ORDER_AETR1234
               ? "AETR1234" : "TAER1234",
           (unsigned long)(settings->arm_channel + 1u),
           (unsigned long)settings->arm_min_us,
           (unsigned long)settings->arm_max_us,
           (unsigned long)(settings->beep_channel + 1u),
           (unsigned long)settings->beep_min_us,
           (unsigned long)settings->beep_max_us,
           flight_settings_are_saved() ? 1u : 0u);
}

static void send_vtx_config(void)
{
    const flight_settings_t *s = flight_settings_get();
    static const char bands[] = "ABEFRL";
    printf("@CFG VTX_CONFIG %s UART%lu %s %c %lu %lu %u\n",
           s->vtx_protocol == VTX_PROTOCOL_TRAMP ? "TRAMP" : s->vtx_protocol == VTX_PROTOCOL_HDZERO_MSP ? "HDZERO_MSP" : "OFF",
           (unsigned long)s->vtx_uart,
           s->vtx_region ? "US" : "EU", bands[s->vtx_band],
           (unsigned long)(s->vtx_channel + 1u),
           (unsigned long)s->vtx_power_mw, flight_settings_are_saved() ? 1u : 0u);
    printf("@CFG VTX_STATUS %s\n", (flight_settings_get()->vtx_protocol == VTX_PROTOCOL_TRAMP ? vtx_tramp_status_name() : msp_displayport_vtx_status_name()));
}

static void send_osd_status(void)
{
    printf("@CFG OSD_STATUS %u %u DIGITAL HD MSP_DISPLAYPORT 00 0 %u\n",
           msp_displayport_is_available() ? 1u : 0u,
           msp_displayport_is_available() && flight_settings_get()->osd_enabled ? 1u : 0u,
           flight_settings_are_saved() ? 1u : 0u);
}

static void send_osd_layout(void)
{
    const flight_settings_t *s = flight_settings_get();
    char pilot[OSD_PILOT_NAME_LENGTH + 1u];
    (void)snprintf(pilot, sizeof(pilot), "%s", s->osd_pilot_name);
    for (size_t i = 0u; pilot[i]; ++i) if (pilot[i] == ' ') pilot[i] = '_';
    printf("@CFG OSD_LAYOUT %lu %lu %lu %lu %lu %lu %lu %lu %s %u\n",
           (unsigned long)(s->osd_element_enabled_mask |
                           (s->vtx_osd_enabled << OSD_ELEMENT_COUNT)),
           (unsigned long)s->osd_element_positions[0],
           (unsigned long)s->osd_element_positions[1],
           (unsigned long)s->osd_element_positions[2],
           (unsigned long)s->osd_element_positions[3],
           (unsigned long)s->osd_element_positions[4],
           (unsigned long)s->vtx_osd_position,
           (unsigned long)s->vtx_osd_position,
           pilot[0] ? pilot : "-", flight_settings_are_saved() ? 1u : 0u);
}

static void send_all_settings(void)
{
    send_pids();
    send_motor_protocol();
    send_board_alignment();
    send_motor_direction();
    send_motor_idle();
    send_rates();
    send_feedforward();
    send_tpa();
    send_filters();
    send_receiver_config();
    send_main_loop();
    send_vbat_multiplier();
    send_vtx_config();
    send_osd_status();
    send_osd_layout();
}

static void send_flight_log_info(const sbus_frame_t *receiver)
{
    sbus_diagnostics_t diagnostics;
    sbus_receiver_get_diagnostics(&diagnostics);
    const unsigned int loss_reason =
        receiver->failsafe ? 1u :
        (!receiver->signal_valid || receiver->frame_lost ? 2u : 0u);
    printf("@CFG FLIGHT_LOG_INFO %lu %u %u %u %lu %lu %lu %u\n",
           (unsigned long)flight_log_count(),
           FLIGHT_LOG_RATE_HZ,
           flight_log_is_recording() ? 1u : 0u,
           loss_reason,
           (unsigned long)(receiver->frame_age_us / 1000u),
           (unsigned long)diagnostics.valid_frames,
           (unsigned long)(diagnostics.parity_errors +
                           diagnostics.stop_errors),
           0u);
}

static void process_command(const char *command,
                            const sbus_frame_t *receiver,
                            bool armed)
{
    if (settings_backup_process(command, armed || arm_mode_active(receiver) ||
                                motor_test_enabled || pid_simulation_enabled)) {
        last_client_activity_us = time_us_32();
        return;
    }
    if (strcmp(command, "HELLO") == 0) {
        restore_active = false;
        backup_snapshot_ready = false;
        client_active = true;
        last_client_activity_us = time_us_32();
#if defined(CYW43_WL_GPIO_LED_PIN)
        const char *board_model = "PICO2_W";
#else
        const char *board_model = "PICO2";
#endif
        printf("@CFG HELLO FlightCode 3 " BACKUP_BOARD " %s %s\n",
               FLIGHTCODE_VERSION, board_model);
        printf("@CFG CAPABILITIES PIDS MOTOR_TEST TELEMETRY MOTOR_PROTOCOL MAIN_LOOP "
               "BOARD_ALIGNMENT MOTOR_DIRECTION MOTOR_IDLE RATES "
               "FEEDFORWARD TPA FILTERS GYRO_CALIBRATION FLIGHT_LOG PID_SIM DFU REBOOT SETTINGS_BACKUP "
               "TELEMETRY_EXT RECEIVER_CONFIG RECEIVER_BIND BATTERY_VOLTAGE VBAT_CALIBRATION "
               "VTX_CONFIG OSD OSD_LAYOUT\n");
        printf("@CFG RECEIVER_PROTOCOLS SBUS ELRS\n");
        printf("@CFG SERIAL_PORTS UART1 UART2\n");
        printf("@CFG IMU %s %u\n",
               imu_get_name(),
               imu_is_available() ? 1u : 0u);
        send_all_settings();
        return;
    }
    if (strcmp(command, "PING") == 0) {
        client_active = true;
        last_client_activity_us = time_us_32();
        if (flight_settings_get()->vtx_protocol == VTX_PROTOCOL_HDZERO_MSP)
            printf("@CFG VTX_LINK_STATUS %s\n", msp_displayport_vtx_status_name());
        else if (flight_settings_get()->vtx_protocol == VTX_PROTOCOL_TRAMP)
            printf("@CFG VTX_STATUS %s\n", vtx_tramp_status_name());
        return;
    }
    if (strcmp(command, "BYE") == 0) {
        restore_active = false;
        backup_snapshot_ready = false;
        client_active = false;
        motor_test_enabled = false;
        pid_simulation_enabled = false;
        flight_log_set_inhibited(false);
        return;
    }
    if (strcmp(command, "GET_PIDS") == 0) {
        send_pids();
        return;
    }
    if (strcmp(command, "GET_MOTOR_PROTOCOL") == 0 ||
        strcmp(command, "GET_DSHOT") == 0) {
        send_motor_protocol();
        return;
    }
    if (strcmp(command, "GET_MAIN_LOOP") == 0) {
        send_main_loop();
        return;
    }
    if (strcmp(command, "GET_VBAT_MULTIPLIER") == 0) {
        send_vbat_multiplier();
        return;
    }
    if (strcmp(command, "GET_BOARD_ALIGNMENT") == 0) {
        send_board_alignment();
        return;
    }
    if (strcmp(command, "GET_MOTOR_DIRECTION") == 0) {
        send_motor_direction();
        return;
    }
    if (strcmp(command, "GET_MOTOR_IDLE") == 0) {
        send_motor_idle();
        return;
    }
    if (strcmp(command, "GET_RATES") == 0) {
        send_rates();
        return;
    }
    if (strcmp(command, "GET_FEEDFORWARD") == 0) {
        send_feedforward();
        return;
    }
    if (strcmp(command, "GET_TPA") == 0) {
        send_tpa();
        return;
    }
    if (strcmp(command, "GET_FILTERS") == 0) {
        send_filters();
        return;
    }
    if (strcmp(command, "GET_RECEIVER_CONFIG") == 0) {
        send_receiver_config();
        return;
    }
    if (strcmp(command, "GET_VTX_CONFIG") == 0) {
        send_vtx_config(); return;
    }
    if (strcmp(command, "GET_OSD_LAYOUT") == 0) {
        send_osd_status(); send_osd_layout(); return;
    }
    if (strcmp(command, "GET_FLIGHT_LOG_INFO") == 0) {
        send_flight_log_info(receiver);
        return;
    }
    if (strcmp(command, "GET_FLIGHT_LOG_METADATA") == 0) {
        flight_log_metadata_t metadata;
        if (!flight_log_get_metadata(&metadata)) {
            printf("@CFG FLIGHT_LOG_METADATA_UNAVAILABLE\n");
            return;
        }
        printf("@CFG FLIGHT_LOG_METADATA_CORE %lu %lu %lu %lu %lu %lu %lu %u %.2f %u %u\n",
               (unsigned long)metadata.version,
               (unsigned long)metadata.main_loop_hz,
               (unsigned long)metadata.gyro_rate_hz,
               (unsigned long)metadata.log_rate_hz,
               (unsigned long)metadata.motor_protocol,
               (unsigned long)metadata.motor_direction_reversed,
               (unsigned long)metadata.receiver_protocol,
               metadata.initial_battery_cells,
               metadata.initial_battery_centivolts / 100.0f,
               FLIGHT_LOG_FORMAT_VERSION_MAJOR,
               FLIGHT_LOG_FORMAT_VERSION_MINOR);
        printf("@CFG FLIGHT_LOG_METADATA_PIDS %lu %lu %lu %lu %lu %lu %lu %lu %lu\n",
               metadata.pids[0], metadata.pids[1], metadata.pids[2],
               metadata.pids[3], metadata.pids[4], metadata.pids[5],
               metadata.pids[6], metadata.pids[7], metadata.pids[8]);
        printf("@CFG FLIGHT_LOG_METADATA_TUNING %.2f %.2f %.2f %.4f %lu %lu %lu %.4f %.2f %.2f %.2f %.2f %.2f %.2f %.2f %.1f\n",
               metadata.rates[0], metadata.rates[1], metadata.rates[2],
               metadata.rates[3], metadata.feedforward[0],
               metadata.feedforward[1], metadata.feedforward[2],
               metadata.tpa[0], metadata.tpa[1], metadata.filters[0],
               metadata.filters[1], metadata.alignment[0],
               metadata.alignment[1], metadata.alignment[2],
               metadata.motor_idle_percent, metadata.reserved / 2.0f);
        printf("@CFG FLIGHT_LOG_METADATA_END\n");
        return;
    }

    unsigned int log_offset;
    unsigned int log_count;
    if (sscanf(command, "GET_FLIGHT_LOG_CHUNK %u %u",
               &log_offset, &log_count) == 2) {
        if (flight_log_is_recording()) {
            printf("@CFG ERROR FLIGHT_LOG_RECORDING\n");
            return;
        }
        if (log_count > 4u) log_count = 4u;
        uint32_t sent = 0u;
        for (; sent < log_count; ++sent) {
            flight_log_record_t item;
            if (!flight_log_get((uint32_t)log_offset + sent, &item)) break;
            printf("@CFG FLIGHT_LOG %lu "
                   "%d %d %d %d %d %d "
                   "%u %u %u %u %u %u %u %u %u %u %u "
                   "%d %d %d %d %d %d %d %d %d %d %d %d "
                   "%lu %d %d %d %d %d %d %d %d %d %u %d %d %d\n",
                   (unsigned long)((uint32_t)log_offset + sent),
                   item.gyro[0], item.gyro[1], item.gyro[2],
                   item.setpoint[0], item.setpoint[1], item.setpoint[2],
                   item.motor[0], item.motor[1], item.motor[2], item.motor[3],
                   item.throttle, item.flags, item.main_loop_us, item.gyro_loop_us,
                   item.battery_centivolts, item.cell_centivolts, item.battery_cells,
                   item.p_term[0], item.p_term[1], item.p_term[2],
                   item.i_term[0], item.i_term[1], item.i_term[2],
                   item.d_filtered[0]/50, item.d_filtered[1]/50, item.d_filtered[2]/50,
                   item.ff_term[0], item.ff_term[1], item.ff_term[2],
                   (unsigned long)item.timestamp_us,
                   item.gyro_raw[0], item.gyro_raw[1], item.gyro_raw[2],
                   item.d_unfiltered[0], item.d_unfiltered[1], item.d_unfiltered[2],
                   item.d_filtered[0], item.d_filtered[1], item.d_filtered[2],
                   item.overwritten_records, item.pid[0], item.pid[1], item.pid[2]);
        }
        printf("@CFG FLIGHT_LOG_CHUNK_END %lu\n",
               (unsigned long)((uint32_t)log_offset + sent));
        return;
    }
    if (strcmp(command, "PID_SIM_RESET") == 0 &&
        pid_simulation_enabled) {
        rate_controller_reset();
        printf("@CFG OK PID_SIM_RESET\n");
        return;
    }
    if (armed) {
        printf("@CFG ERROR ARMED\n");
        return;
    }
    if (strcmp(command, "BIND_RECEIVER") == 0) {
        if (motor_test_enabled || pid_simulation_enabled) {
            printf("@CFG ERROR BIND_BUSY\n");
        } else if (flight_settings_get()->receiver_protocol != RECEIVER_PROTOCOL_CRSF) {
            printf("@CFG ERROR BIND_REQUIRES_ELRS\n");
        } else {
            printf(sbus_receiver_bind() ? "@CFG OK BIND_RECEIVER\n"
                          : "@CFG ERROR BIND_TX_FAILED\n");
        }
        return;
    }
    if (strcmp(command, "CALIBRATE_GYRO") == 0) {
        rate_controller_start_calibration();
        printf("@CFG OK CALIBRATE_GYRO\n");
        return;
    }
    if (strcmp(command, "ENTER_DFU") == 0) {
        motor_test_enabled = false;
        pid_simulation_enabled = false;
        memset(motor_test_percent, 0, sizeof(motor_test_percent));
        dfu_pending = true;
        dfu_at_us = time_us_32() + DFU_DELAY_US;
        printf("@CFG OK ENTER_DFU\n");
        return;
    }
    if (strcmp(command, "REBOOT") == 0) {
        if (armed) {
            printf("@CFG ERROR ARMED\n");
            return;
        }
        reboot_pending = true;
        reboot_at_us = time_us_32() + DFU_DELAY_US;
        printf("@CFG OK REBOOT\n");
        return;
    }

    unsigned int enable;
    if (sscanf(command, "PID_SIM_ENABLE %u", &enable) == 1) {
        pid_simulation_enabled = enable != 0u;
        motor_test_enabled = false;
        memset(motor_test_percent, 0, sizeof(motor_test_percent));
        flight_log_set_inhibited(pid_simulation_enabled);
        printf("@CFG OK PID_SIM_%s\n",
               pid_simulation_enabled ? "ENABLED" : "DISABLED");
        return;
    }
    if (sscanf(command, "MOTOR_TEST_ENABLE %u", &enable) == 1) {
        if (enable == 0u) {
            motor_test_enabled = false;
            memset(motor_test_percent, 0, sizeof(motor_test_percent));
            printf("@CFG OK MOTOR_TEST_DISABLED\n");
        } else if (arm_mode_active(receiver)) {
            printf("@CFG ERROR ARM_SWITCH\n");
        } else {
            pid_simulation_enabled = false;
            flight_log_set_inhibited(false);
            motor_test_enabled = true;
            last_motor_test_us = time_us_32();
            printf("@CFG OK MOTOR_TEST_ENABLED\n");
        }
        return;
    }

    float test[4];
    if (sscanf(command, "MOTOR_TEST %f %f %f %f",
               &test[0], &test[1], &test[2], &test[3]) == 4) {
        if (!motor_test_enabled) {
            printf("@CFG ERROR MOTOR_TEST_DISABLED\n");
            return;
        }
        for (uint8_t i = 0u; i < 4u; ++i) {
            if (test[i] < 0.0f || test[i] > 100.0f) {
                printf("@CFG ERROR MOTOR_TEST_RANGE\n");
                return;
            }
            motor_test_percent[i] = (uint8_t)(test[i] + 0.5f);
        }
        last_motor_test_us = time_us_32();
        return;
    }

    flight_settings_t settings = *flight_settings_get();
    unsigned int osd_enabled;
    if (sscanf(command, "SET_OSD_ENABLED %u", &osd_enabled) == 1) {
        settings.osd_enabled = osd_enabled;
        printf(flight_settings_set(&settings) ? "@CFG OK SET_OSD_ENABLED\n" :
               "@CFG ERROR INVALID_OSD_CONFIG\n");
        send_osd_status();
        return;
    }
    unsigned int mask, positions[7];
    char pilot[OSD_PILOT_NAME_LENGTH + 1u];
    if (sscanf(command, "SET_OSD_LAYOUT %u %u %u %u %u %u %u %u %12s",
               &mask, &positions[0], &positions[1], &positions[2],
               &positions[3], &positions[4], &positions[5], &positions[6],
               pilot) == 9) {
        settings.osd_element_enabled_mask = mask & ((1u << OSD_ELEMENT_COUNT) - 1u);
        settings.vtx_osd_enabled = (mask >> OSD_ELEMENT_COUNT) & 1u;
        for (uint8_t i = 0u; i < OSD_ELEMENT_COUNT; ++i)
            settings.osd_element_positions[i] = positions[i];
        settings.vtx_osd_position = positions[5];
        if (strcmp(pilot, "-") == 0) pilot[0] = '\0';
        for (size_t i = 0u; pilot[i]; ++i) if (pilot[i] == '_') pilot[i] = ' ';
        (void)snprintf(settings.osd_pilot_name,
                       sizeof(settings.osd_pilot_name), "%s", pilot);
        printf(flight_settings_set(&settings) ? "@CFG OK SET_OSD_LAYOUT\n" :
               "@CFG ERROR INVALID_OSD_LAYOUT\n");
        send_osd_layout();
        return;
    }
    char protocol[16], port[8], region[4], band;
    unsigned int channel, power;
    if (sscanf(command, "SET_VTX_CONFIG %15s %7s %3s %c %u %u",
               protocol, port, region, &band, &channel, &power) == 6) {
        if (strcmp(protocol, "HDZERO_MSP") == 0)
            settings.vtx_protocol = VTX_PROTOCOL_HDZERO_MSP;
        else if (strcmp(protocol, "TRAMP") == 0)
            settings.vtx_protocol = VTX_PROTOCOL_TRAMP;
        else if (strcmp(protocol, "OFF") == 0)
            settings.vtx_protocol = VTX_PROTOCOL_OFF;
        else { printf("@CFG ERROR INVALID_VTX_PROTOCOL\n"); return; }
        if (strcmp(port, "UART1") != 0 && strcmp(port, "UART2") != 0) {
            printf("@CFG ERROR INVALID_VTX_PORT\n"); return;
        }
        settings.vtx_uart = strcmp(port, "UART1") == 0 ? 1u : 2u;
        if (strcmp(region, "EU") == 0) settings.vtx_region = 0u;
        else if (strcmp(region, "US") == 0) settings.vtx_region = 1u;
        else { printf("@CFG ERROR INVALID_VTX_REGION\n"); return; }
        const char *band_position = strchr("ABEFRL", band);
        if (!band_position || channel < 1u || channel > 8u ||
            power < 1u || power > 2000u) {
            printf("@CFG ERROR INVALID_VTX_CHANNEL\n"); return;
        }
        settings.vtx_band = (uint32_t)(band_position - "ABEFRL");
        settings.vtx_channel = channel - 1u;
        settings.vtx_power_mw = power;
        if (flight_settings_set(&settings)) {
            msp_displayport_init();
            printf("@CFG OK SET_VTX_CONFIG\n");
        } else printf("@CFG ERROR INVALID_VTX_CONFIG\n");
        send_vtx_config(); send_osd_status();
        return;
    }
    if (sscanf(command, "SET_VBAT_MULTIPLIER %f",
               &settings.vbat_multiplier) == 1) {
        printf(flight_settings_set(&settings)
                   ? "@CFG OK SET_VBAT_MULTIPLIER\n"
                   : "@CFG ERROR INVALID_VBAT_MULTIPLIER\n");
        send_vbat_multiplier();
        return;
    }
    char receiver_protocol[8], receiver_port[8], receiver_order[16];
    unsigned int arm_channel, arm_min, arm_max;
    unsigned int beep_channel, beep_min, beep_max;
    const int receiver_with_port = sscanf(
        command, "SET_RECEIVER_CONFIG %7s %7s %15s %u %u %u %u %u %u",
        receiver_protocol, receiver_port, receiver_order, &arm_channel,
        &arm_min, &arm_max, &beep_channel, &beep_min, &beep_max);
    if (receiver_with_port == 9) {
        if ((strcmp(receiver_protocol, "SBUS") != 0 &&
             strcmp(receiver_protocol, "ELRS") != 0) ||
            (strcmp(receiver_port, "UART1") != 0 &&
             strcmp(receiver_port, "UART2") != 0)) {
            printf("@CFG ERROR INVALID_RECEIVER_CONFIG\n");
            return;
        }
        settings.receiver_uart = strcmp(receiver_port, "UART1") == 0 ? 1u : 2u;
        settings.receiver_protocol = strcmp(receiver_protocol, "ELRS") == 0
                                         ? RECEIVER_PROTOCOL_CRSF
                                         : RECEIVER_PROTOCOL_SBUS;
        if (strcmp(receiver_order, "TAER1234") == 0) {
            settings.receiver_channel_order = RECEIVER_ORDER_TAER1234;
        } else if (strcmp(receiver_order, "AETR1234") == 0) {
            settings.receiver_channel_order = RECEIVER_ORDER_AETR1234;
        } else if (arm_channel < 5u || arm_channel > SBUS_CHANNEL_COUNT ||
                   beep_channel < 5u || beep_channel > SBUS_CHANNEL_COUNT) {
            printf("@CFG ERROR INVALID_RECEIVER_CONFIG\n");
            return;
        } else {
            printf("@CFG ERROR INVALID_RECEIVER_CONFIG\n");
            return;
        }
        if (arm_channel < 5u || arm_channel > SBUS_CHANNEL_COUNT ||
            beep_channel < 5u || beep_channel > SBUS_CHANNEL_COUNT) {
            printf("@CFG ERROR INVALID_RECEIVER_CONFIG\n");
            return;
        }
        settings.arm_channel = arm_channel - 1u;
        settings.arm_min_us = arm_min;
        settings.arm_max_us = arm_max;
        settings.beep_channel = beep_channel - 1u;
        settings.beep_min_us = beep_min;
        settings.beep_max_us = beep_max;
        const bool applied = flight_settings_set(&settings) &&
                             sbus_receiver_set_protocol(
                                 settings.receiver_protocol);
        printf(applied ? "@CFG OK SET_RECEIVER_CONFIG\n"
                       : "@CFG ERROR INVALID_RECEIVER_CONFIG\n");
        send_receiver_config();
        return;
    }
    if (sscanf(command, "SET_TPA %f %f",
               &settings.tpa_attenuation,
               &settings.tpa_breakpoint_percent) == 2) {
        printf(flight_settings_set(&settings)
                   ? "@CFG OK SET_TPA\n"
                   : "@CFG ERROR INVALID_TPA\n");
        send_tpa();
        return;
    }
    if (sscanf(command, "SET_FILTERS %f %f %f",
               &settings.gyro_lpf_hz,
               &settings.dterm_lpf_hz,
               &settings.dynamic_d_boost_percent) == 3) {
        const bool applied = flight_settings_set(&settings);
        printf(applied ? "@CFG OK SET_FILTERS\n"
                       : "@CFG ERROR INVALID_FILTERS\n");
        if (applied) {
            rate_controller_reset();
        }
        send_filters();
        return;
    }
    unsigned long feedforward[3];
    if (sscanf(command, "SET_FEEDFORWARD %lu %lu %lu",
               &feedforward[0], &feedforward[1], &feedforward[2]) == 3) {
        settings.roll_feedforward = (uint32_t)feedforward[0];
        settings.pitch_feedforward = (uint32_t)feedforward[1];
        settings.yaw_feedforward = (uint32_t)feedforward[2];
        printf(flight_settings_set(&settings)
                   ? "@CFG OK SET_FEEDFORWARD\n"
                   : "@CFG ERROR INVALID_FEEDFORWARD\n");
        send_feedforward();
        return;
    }
    if (sscanf(command, "SET_RATES %f %f %f %f",
               &settings.roll_rate_dps,
               &settings.pitch_rate_dps,
               &settings.yaw_rate_dps,
               &settings.rate_expo) == 4) {
        printf(flight_settings_set(&settings)
                   ? "@CFG OK SET_RATES\n"
                   : "@CFG ERROR INVALID_RATES\n");
        send_rates();
        return;
    }
    if (sscanf(command, "SET_MOTOR_IDLE %f",
               &settings.motor_idle_percent) == 1) {
        printf(flight_settings_set(&settings)
                   ? "@CFG OK SET_MOTOR_IDLE\n"
                   : "@CFG ERROR INVALID_MOTOR_IDLE\n");
        send_motor_idle();
        return;
    }

    unsigned int main_loop_hz, gyro_rate_hz;
    if (sscanf(command, "SET_MAIN_LOOP %u %u", &main_loop_hz,
               &gyro_rate_hz) == 2) {
        settings = *flight_settings_get();
        settings.main_loop_hz = main_loop_hz;
        settings.gyro_rate_hz = gyro_rate_hz;
        if (armed) {
            printf("@CFG ERROR ARMED\n");
        } else if (flight_settings_set(&settings)) {
            printf("@CFG OK SET_MAIN_LOOP REBOOT_REQUIRED\n");
            send_main_loop();
        } else {
            printf("@CFG ERROR INVALID_MAIN_LOOP\n");
        }
        return;
    }
    char name[24];
    if (sscanf(command, "SET_MOTOR_DIRECTION %23s", name) == 1) {
        if (strcmp(name, "NORMAL") == 0) {
            settings.motor_direction_reversed = 0u;
        } else if (strcmp(name, "REVERSED") == 0) {
            settings.motor_direction_reversed = 1u;
        } else {
            printf("@CFG ERROR INVALID_MOTOR_DIRECTION\n");
            return;
        }
        printf(flight_settings_set(&settings)
                   ? "@CFG OK SET_MOTOR_DIRECTION\n"
                   : "@CFG ERROR SET_MOTOR_DIRECTION\n");
        send_motor_direction();
        return;
    }
    if (sscanf(command, "SET_BOARD_ALIGNMENT %f %f %f",
               &settings.board_roll_deg,
               &settings.board_pitch_deg,
               &settings.board_yaw_deg) == 3) {
        printf(flight_settings_set(&settings)
                   ? "@CFG OK SET_BOARD_ALIGNMENT\n"
                   : "@CFG ERROR INVALID_BOARD_ALIGNMENT\n");
        rate_controller_start_calibration();
        send_board_alignment();
        return;
    }
    unsigned long pids[9];
    if (sscanf(command,
               "SET_PIDS %lu %lu %lu %lu %lu %lu %lu %lu %lu",
               &pids[0], &pids[1], &pids[2],
               &pids[3], &pids[4], &pids[5],
               &pids[6], &pids[7], &pids[8]) == 9) {
        settings.roll = (pid_settings_t){(uint32_t)pids[0], (uint32_t)pids[1],
                                         (uint32_t)pids[2]};
        settings.pitch = (pid_settings_t){(uint32_t)pids[3], (uint32_t)pids[4],
                                          (uint32_t)pids[5]};
        settings.yaw = (pid_settings_t){(uint32_t)pids[6], (uint32_t)pids[7],
                                        (uint32_t)pids[8]};
        printf(flight_settings_set(&settings)
                   ? "@CFG OK SET_PIDS\n"
                   : "@CFG ERROR INVALID_PIDS\n");
        rate_controller_reset();
        send_pids();
        return;
    }
    if (strcmp(command, "SAVE_PIDS") == 0 ||
        strcmp(command, "SAVE_SETTINGS") == 0) {
        printf(flight_settings_save()
                   ? "@CFG OK SAVE_SETTINGS\n"
                   : "@CFG ERROR SAVE_SETTINGS\n");
        send_all_settings();
        return;
    }
    if (strcmp(command, "RESET_PIDS") == 0) {
        flight_settings_reset_tuning_defaults(&settings);
        printf(flight_settings_set(&settings)
                   ? "@CFG OK RESET_PIDS\n"
                   : "@CFG ERROR RESET_PIDS\n");
        rate_controller_reset();
        send_pids();
        send_rates();
        send_feedforward();
        send_tpa();
        send_filters();
        send_main_loop();
        return;
    }
    if (sscanf(command, "SET_MOTOR_PROTOCOL %23s", name) == 1) {
        unsigned int rate;
        if (sscanf(name, "DSHOT%u", &rate) != 1 ||
            !esc_controller_set_dshot_rate(rate)) {
            printf("@CFG ERROR INVALID_MOTOR_PROTOCOL\n");
            return;
        }
        settings.dshot_rate_kbps = rate;
        printf(flight_settings_set(&settings)
                   ? "@CFG OK SET_MOTOR_PROTOCOL\n"
                   : "@CFG ERROR SET_MOTOR_PROTOCOL\n");
        send_motor_protocol();
        return;
    }
    unsigned int rate;
    if (sscanf(command, "SET_DSHOT %u", &rate) == 1) {
        if (!esc_controller_set_dshot_rate(rate)) {
            printf("@CFG ERROR DSHOT_RATE\n");
            return;
        }
        settings.dshot_rate_kbps = rate;
        flight_settings_set(&settings);
        send_motor_protocol();
        return;
    }
    printf("@CFG ERROR UNKNOWN_COMMAND\n");
}

void config_protocol_init(void)
{
    input_length = 0u;
    client_active = false;
    last_client_activity_us = 0u;
    motor_test_enabled = false;
    pid_simulation_enabled = false;
    memset(motor_test_percent, 0, sizeof(motor_test_percent));
    dfu_pending = false;
    reboot_pending = false;
    am32_passthrough_init(am32_stdio_write);
}

void config_protocol_update(const sbus_frame_t *receiver, bool armed)
{
    int character;
    while ((character = getchar_timeout_us(0u)) != PICO_ERROR_TIMEOUT) {
        if (am32_passthrough_consume((uint8_t)character, armed)) continue;
        if (character == '\r') continue;
        if (character == '\n') {
            input_line[input_length] = '\0';
            if (input_length > 0u) {
                process_command(input_line, receiver, armed);
            }
            input_length = 0u;
        } else if (input_length < CONFIG_LINE_LENGTH - 1u) {
            input_line[input_length++] = (char)character;
        } else {
            input_length = 0u;
            printf("@CFG ERROR LINE_TOO_LONG\n");
        }
    }

    if (dfu_pending && (int32_t)(time_us_32() - dfu_at_us) >= 0) {
        reset_usb_boot(0u, 0u);
    }
    if (reboot_pending && (int32_t)(time_us_32() - reboot_at_us) >= 0) {
        watchdog_reboot(0u, 0u, 0u);
    }
    if (client_active &&
        time_us_32() - last_client_activity_us >
            CONFIG_CLIENT_TIMEOUT_US) {
        client_active = false;
        motor_test_enabled = false;
        pid_simulation_enabled = false;
        flight_log_set_inhibited(false);
    }
}

bool config_protocol_is_client_active(void)
{
    return client_active;
}

bool config_protocol_motor_output_suppressed(void)
{
    return pid_simulation_enabled || am32_passthrough_active();
}

bool config_protocol_esc_passthrough_active(void)
{
    return am32_passthrough_active();
}

bool config_protocol_pid_simulation_enabled(void)
{
    return pid_simulation_enabled;
}

bool config_protocol_get_motor_test(const sbus_frame_t *receiver,
                                    uint8_t output[4])
{
    if (!motor_test_enabled ||
        arm_mode_active(receiver) ||
        time_us_32() - last_motor_test_us > MOTOR_TEST_TIMEOUT_US) {
        motor_test_enabled = false;
        memset(motor_test_percent, 0, sizeof(motor_test_percent));
        return false;
    }
    memcpy(output, motor_test_percent, sizeof(motor_test_percent));
    return true;
}

void config_protocol_send_telemetry(const sbus_frame_t *receiver,
                                    const imu_sample_t *imu,
                                    bool armed,
                                    float loop_frequency_hz,
                                    uint32_t max_loop_period_us,
                                    const rate_controller_output_t *control)
{
    if (!client_active) return;

    char battery_line[48];
    telemetry_text_t battery_text = {battery_line, sizeof(battery_line), 0U, true};
    telemetry_literal(&battery_text, "@CFG BATTERY_VOLTAGE");
    telemetry_fixed(&battery_text, battery_voltage_get(), 2U);
    telemetry_char(&battery_text, '\n');
    if (battery_text.valid) printf("%s", battery_line);

    static uint32_t last_sbus_diagnostics_us;
    const uint32_t now_us = time_us_32();
    if ((uint32_t)(now_us - last_sbus_diagnostics_us) >= 500000u) {
        last_sbus_diagnostics_us = now_us;
        sbus_diagnostics_t diagnostics;
        sbus_receiver_get_diagnostics(&diagnostics);
        printf("@CFG SBUS_DIAGNOSTICS %u %lu %lu %lu %u %u %u\n",
               receiver->signal_valid ? 1u : 0u,
               (unsigned long)(receiver->frame_age_us / 1000u),
               (unsigned long)diagnostics.valid_frames,
               (unsigned long)(diagnostics.parity_errors +
                               diagnostics.stop_errors),
               0u, 0u, 0u);
    }

    imu_sample_t corrected;
    rate_controller_get_corrected_imu(imu, &corrected);
    char output[384];
    telemetry_text_t text = {output, sizeof(output), 0U, true};
    telemetry_literal(&text, "@CFG TELEMETRY");
    telemetry_uint(&text, time_us_32());
    telemetry_uint(&text, receiver->signal_valid ? 1U : 0U);
    telemetry_uint(&text, armed ? 1U : 0U);
    telemetry_fixed(&text, loop_frequency_hz, 1U);
    telemetry_fixed(&text, corrected.gyro_x_dps, 3U);
    telemetry_fixed(&text, corrected.gyro_y_dps, 3U);
    telemetry_fixed(&text, corrected.gyro_z_dps, 3U);
    telemetry_fixed(&text, corrected.accel_x_g, 3U);
    telemetry_fixed(&text, corrected.accel_y_g, 3U);
    telemetry_fixed(&text, corrected.accel_z_g, 3U);
    for (uint8_t i = 0U; i < SBUS_CHANNEL_COUNT; ++i) {
        telemetry_uint(&text, receiver->signal_valid ? receiver->channel_us[i] : 0U);
    }
    for (uint8_t i = 0U; i < 4U; ++i) {
        telemetry_fixed(&text, control->motor_percent[i], 2U);
    }
    telemetry_uint(&text, rate_controller_is_calibrated() ? 1U : 0U);
    telemetry_uint(&text, max_loop_period_us);
    telemetry_fixed(&text, imu->gyro_x_dps, 3U);
    telemetry_fixed(&text, imu->gyro_y_dps, 3U);
    telemetry_fixed(&text, imu->gyro_z_dps, 3U);
    telemetry_uint(&text, rate_controller_get_calibration_samples());
    telemetry_fixed(&text, imu->temperature_c, 2U);
    telemetry_char(&text, '\n');
    if (text.valid) {
        printf("%s", output);
    }

}
