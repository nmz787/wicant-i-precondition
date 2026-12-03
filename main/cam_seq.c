/*
 * cam_seq.c - programmable camera-view transition replay for ADAS_PARK.
 *
 * See cam_seq.h for the schema and the ironiq RX-triggered overwrite scheme.
 */

#include "cam_seq.h"
#include "cJSON.h"
#include "esp_log.h"
#include "esp_timer.h"
#include "freertos/FreeRTOS.h"
#include "freertos/semphr.h"
#include <string.h>
#include <stdlib.h>

static const char *TAG = "cam_seq";

static cam_seq_t s_seq;
static bool s_armed = false;
static int64_t s_arm_start_us = 0;
static uint32_t s_next_edge = 0;
static uint32_t s_overwrites_sent = 0;
static uint32_t s_edges_sent = 0;
static SemaphoreHandle_t s_mutex = NULL;

/* ------------------------------------------------------------------ */
/* CRC-16/CCITT-FALSE (poly 0x1021, init 0, no reflection)             */
/* ------------------------------------------------------------------ */

static uint16_t crc16_ccitt(const uint8_t *data, size_t len)
{
    uint16_t crc = 0;
    for (size_t i = 0; i < len; i++) {
        crc ^= (uint16_t)data[i] << 8;
        for (int b = 0; b < 8; b++) {
            crc = (crc & 0x8000) ? (uint16_t)((crc << 1) ^ 0x1021)
                                 : (uint16_t)(crc << 1);
        }
    }
    return crc;
}

/* ------------------------------------------------------------------ */
/* JSON parsing helpers                                                */
/* ------------------------------------------------------------------ */

static bool parse_hex_u32(const char *s, uint32_t *out)
{
    if (s == NULL || *s == '\0') {
        return false;
    }
    char *end = NULL;
    unsigned long v = strtoul(s, &end, 0);
    if (end == s || *end != '\0') {
        return false;
    }
    *out = (uint32_t)v;
    return true;
}

static bool parse_hex_bytes(const char *s, uint8_t *out, uint8_t *out_len)
{
    if (s == NULL) {
        return false;
    }
    size_t n = strlen(s);
    if (n == 0 || (n % 2) != 0 || n / 2 > CAM_SEQ_MAX_DATA) {
        return false;
    }
    for (size_t i = 0; i < n; i += 2) {
        char hb[3] = { s[i], s[i + 1], '\0' };
        char *end = NULL;
        unsigned long v = strtoul(hb, &end, 16);
        if (end != hb + 2) {
            return false;
        }
        out[i / 2] = (uint8_t)v;
    }
    *out_len = (uint8_t)(n / 2);
    return true;
}

/* ------------------------------------------------------------------ */
/* Load                                                                */
/* ------------------------------------------------------------------ */

bool cam_seq_load(const cam_seq_t *seq)
{
    if (seq == NULL) {
        return false;
    }
    if (s_armed) {
        ESP_LOGW(TAG, "refusing to load while armed");
        return false;
    }
    xSemaphoreTake(s_mutex, portMAX_DELAY);
    s_seq = *seq;
    s_next_edge = 0;
    xSemaphoreGive(s_mutex);
    ESP_LOGI(TAG, "loaded %u overwrites, %u edges, %lu ms",
             seq->overwrite_count, seq->edge_count,
             (unsigned long)seq->duration_ms);
    return true;
}

bool cam_seq_load_json(const char *json, size_t len)
{
    cJSON *root = cJSON_ParseWithLength(json, len);
    if (root == NULL) {
        ESP_LOGW(TAG, "JSON parse failed");
        return false;
    }

    /* cam_seq_t is ~5.7 KB; the httpd task stack is only 5120 bytes, so the
     * temporary sequence must live on the heap, not the stack. */
    cam_seq_t *seq = calloc(1, sizeof(cam_seq_t));
    if (seq == NULL) {
        cJSON_Delete(root);
        ESP_LOGW(TAG, "out of memory");
        return false;
    }
    bool ok = true;

    cJSON *dur = cJSON_GetObjectItemCaseSensitive(root, "duration_ms");
    if (cJSON_IsNumber(dur)) {
        seq->duration_ms = (uint32_t)dur->valuedouble;
    } else {
        ESP_LOGW(TAG, "missing duration_ms");
        ok = false;
    }

    cJSON *ow = cJSON_GetObjectItemCaseSensitive(root, "overwrites");
    if (cJSON_IsArray(ow)) {
        cJSON *it = NULL;
        cJSON_ArrayForEach(it, ow) {
            if (seq->overwrite_count >= CAM_SEQ_MAX_OVERWRITES) {
                ESP_LOGW(TAG, "too many overwrites");
                ok = false;
                break;
            }
            cam_seq_overwrite_t *o = &seq->overwrites[seq->overwrite_count];
            memset(o, 0, sizeof(*o));
            o->mask = 0xFF;
            o->crc_start = 2;
            o->crc_suffix[0] = 0x30;
            o->crc_suffix[1] = 0x01;
            o->crc_suffix_len = 2;

            cJSON *id = cJSON_GetObjectItemCaseSensitive(it, "id");
            cJSON *bi = cJSON_GetObjectItemCaseSensitive(it, "byte");
            cJSON *mask = cJSON_GetObjectItemCaseSensitive(it, "mask");
            cJSON *val = cJSON_GetObjectItemCaseSensitive(it, "value");
            cJSON *cx = cJSON_GetObjectItemCaseSensitive(it, "crc_xor");
            cJSON *cs = cJSON_GetObjectItemCaseSensitive(it, "crc_start");
            cJSON *csuf = cJSON_GetObjectItemCaseSensitive(it, "crc_suffix");
            cJSON *burst = cJSON_GetObjectItemCaseSensitive(it, "burst");

            if (!cJSON_IsString(id) || !parse_hex_u32(id->valuestring, &o->id)) {
                ok = false; break;
            }
            if (!cJSON_IsNumber(bi)) { ok = false; break; }
            o->byte_index = (uint8_t)bi->valuedouble;
            if (cJSON_IsString(mask)) {
                uint32_t m; if (!parse_hex_u32(mask->valuestring, &m)) { ok = false; break; }
                o->mask = (uint8_t)m;
            }
            if (cJSON_IsString(val)) {
                uint32_t v; if (!parse_hex_u32(val->valuestring, &v)) { ok = false; break; }
                o->value = (uint8_t)v;
            }
            cJSON *stages = cJSON_GetObjectItemCaseSensitive(it, "stages");
            if (cJSON_IsArray(stages)) {
                cJSON *sit = NULL;
                cJSON_ArrayForEach(sit, stages) {
                    if (o->stage_count >= CAM_SEQ_MAX_STAGES) {
                        ok = false; break;
                    }
                    cJSON *st = cJSON_GetObjectItemCaseSensitive(sit, "t_ms");
                    cJSON *sv = cJSON_GetObjectItemCaseSensitive(sit, "value");
                    if (!cJSON_IsNumber(st) || !cJSON_IsString(sv)) {
                        ok = false; break;
                    }
                    uint32_t svv;
                    if (!parse_hex_u32(sv->valuestring, &svv)) { ok = false; break; }
                    o->stages[o->stage_count].t_ms = (uint32_t)st->valuedouble;
                    o->stages[o->stage_count].value = (uint8_t)svv;
                    o->stage_count++;
                }
                if (!ok) break;
            }
            if (cJSON_IsString(cx)) {
                uint32_t x; if (!parse_hex_u32(cx->valuestring, &x)) { ok = false; break; }
                o->crc_xor = (uint16_t)x;
                o->has_crc = true;
            }
            if (cJSON_IsNumber(cs)) {
                o->crc_start = (uint8_t)cs->valuedouble;
            }
            if (cJSON_IsString(csuf)) {
                uint8_t tmp[2]; uint8_t tl = 0;
                if (!parse_hex_bytes(csuf->valuestring, tmp, &tl) || tl != 2) {
                    ok = false; break;
                }
                o->crc_suffix[0] = tmp[0];
                o->crc_suffix[1] = tmp[1];
                o->crc_suffix_len = 2;
            }
            if (cJSON_IsNumber(burst)) {
                int bv = (int)burst->valuedouble;
                if (bv < 1 || bv > 255) { ok = false; break; }
                o->burst = (uint8_t)bv;
            } else {
                o->burst = 1;
            }
            seq->overwrite_count++;
        }
    }

    cJSON *ed = cJSON_GetObjectItemCaseSensitive(root, "edges");
    if (cJSON_IsArray(ed)) {
        cJSON *it = NULL;
        cJSON_ArrayForEach(it, ed) {
            if (seq->edge_count >= CAM_SEQ_MAX_EDGES) {
                ESP_LOGW(TAG, "too many edges");
                ok = false;
                break;
            }
            cam_seq_edge_t *e = &seq->edges[seq->edge_count];
            memset(e, 0, sizeof(*e));

            cJSON *t = cJSON_GetObjectItemCaseSensitive(it, "t_ms");
            cJSON *id = cJSON_GetObjectItemCaseSensitive(it, "id");
            cJSON *fd = cJSON_GetObjectItemCaseSensitive(it, "fd");
            cJSON *data = cJSON_GetObjectItemCaseSensitive(it, "data");

            if (!cJSON_IsNumber(t)) { ok = false; break; }
            e->t_ms = (uint32_t)t->valuedouble;
            if (!cJSON_IsString(id) || !parse_hex_u32(id->valuestring, &e->id)) {
                ok = false; break;
            }
            if (cJSON_IsBool(fd)) {
                e->fd = cJSON_IsTrue(fd);
            }
            if (!cJSON_IsString(data) ||
                !parse_hex_bytes(data->valuestring, e->data, &e->dlc)) {
                ok = false; break;
            }
            seq->edge_count++;
        }
    }

    cJSON_Delete(root);

    if (!ok) {
        ESP_LOGW(TAG, "sequence JSON invalid");
        free(seq);
        return false;
    }
    bool r = cam_seq_load(seq);
    free(seq);
    return r;
}

/* ------------------------------------------------------------------ */
/* Arm / disarm                                                        */
/* ------------------------------------------------------------------ */

bool cam_seq_arm(void)
{
    xSemaphoreTake(s_mutex, portMAX_DELAY);
    if (s_seq.overwrite_count == 0 && s_seq.edge_count == 0) {
        xSemaphoreGive(s_mutex);
        ESP_LOGW(TAG, "no sequence loaded");
        return false;
    }
    s_armed = true;
    s_arm_start_us = esp_timer_get_time();
    s_next_edge = 0;
    s_overwrites_sent = 0;
    s_edges_sent = 0;
    xSemaphoreGive(s_mutex);
    ESP_LOGI(TAG, "armed (%lu ms)", (unsigned long)s_seq.duration_ms);
    return true;
}

bool cam_seq_disarm(void)
{
    xSemaphoreTake(s_mutex, portMAX_DELAY);
    s_armed = false;
    xSemaphoreGive(s_mutex);
    ESP_LOGI(TAG, "disarmed");
    return true;
}

bool cam_seq_is_armed(void)
{
    return s_armed;
}

void cam_seq_get_status(bool *armed, uint32_t *duration_ms,
                        uint32_t *elapsed_ms, uint8_t *overwrite_count,
                        uint8_t *edge_count)
{
    xSemaphoreTake(s_mutex, portMAX_DELAY);
    if (armed) *armed = s_armed;
    if (duration_ms) *duration_ms = s_seq.duration_ms;
    if (elapsed_ms) {
        *elapsed_ms = s_armed
            ? (uint32_t)((esp_timer_get_time() - s_arm_start_us) / 1000)
            : 0;
    }
    if (overwrite_count) *overwrite_count = s_seq.overwrite_count;
    if (edge_count) *edge_count = s_seq.edge_count;
    xSemaphoreGive(s_mutex);
}

void cam_seq_get_fired(uint32_t *overwrites_sent, uint32_t *edges_sent)
{
    xSemaphoreTake(s_mutex, portMAX_DELAY);
    if (overwrites_sent) *overwrites_sent = s_overwrites_sent;
    if (edges_sent) *edges_sent = s_edges_sent;
    xSemaphoreGive(s_mutex);
}

/* ------------------------------------------------------------------ */
/* Edge firing (lazy, driven by RX traffic)                            */
/* ------------------------------------------------------------------ */

static void fire_due_edges(uint32_t elapsed_ms)
{
    while (s_next_edge < s_seq.edge_count &&
           s_seq.edges[s_next_edge].t_ms <= elapsed_ms) {
        const cam_seq_edge_t *e = &s_seq.edges[s_next_edge];
        s_next_edge++;

        if (e->fd) {
            can_fd_message_t m = {0};
            m.id = e->id;
            m.dlc = can_fd_len_to_dlc(e->dlc);
            m.flags = CAN_FD_FLAG_BRS;
            memcpy(m.data, e->data, e->dlc);
            can_send_fd(CAN_BUS_1, &m, pdMS_TO_TICKS(2));
        } else {
            twai_message_t m = {0};
            m.identifier = e->id;
            m.data_length_code = e->dlc;
            m.extd = (e->id > 0x7FF);
            memcpy(m.data, e->data, e->dlc);
            can_send(CAN_BUS_1, &m, pdMS_TO_TICKS(2));
        }
        s_edges_sent++;
        ESP_LOGI(TAG, "edge +%lu ms 0x%03lX %s",
                 (unsigned long)e->t_ms, (unsigned long)e->id,
                 e->fd ? "FD" : "CL");
    }
}

/* ------------------------------------------------------------------ */
/* RX hooks                                                            */
/* ------------------------------------------------------------------ */

/* Resolve the target value for an overwrite at the given elapsed ms. */
static uint8_t overwrite_value(const cam_seq_overwrite_t *o, uint32_t elapsed_ms)
{
    uint8_t v = o->value;
    for (uint8_t s = 0; s < o->stage_count; s++) {
        if (o->stages[s].t_ms <= elapsed_ms) {
            v = o->stages[s].value;
        } else {
            break;
        }
    }
    return v;
}

static void apply_overwrites_fd(can_fd_message_t *msg)
{
    uint32_t elapsed = (uint32_t)((esp_timer_get_time() - s_arm_start_us) / 1000);
    bool modified = false;
    uint8_t burst = 1;
    uint8_t crc_start = 0;
    uint8_t crc_suffix[2] = {0x30, 0x01};
    uint8_t crc_suffix_len = 2;
    uint16_t crc_xor = 0;
    bool has_crc = false;

    /* Apply every matching overwrite to the SAME frame, then recompute the
     * CRC once and transmit once. Sending after each overwrite would emit
     * intermediate frames (e.g. b4 changed but b24 not yet) that the receiver
     * rejects because the paired bytes are always equal in real traffic. */
    for (uint8_t i = 0; i < s_seq.overwrite_count; i++) {
        const cam_seq_overwrite_t *o = &s_seq.overwrites[i];
        if (msg->id != o->id) {
            continue;
        }
        if (o->byte_index >= CAM_SEQ_MAX_DATA) {
            continue;
        }
        uint8_t target = overwrite_value(o, elapsed);
        uint8_t cur = msg->data[o->byte_index] & o->mask;
        if (cur != target) {
            msg->data[o->byte_index] = (msg->data[o->byte_index] & ~o->mask) | target;
            modified = true;
        }
        if (o->burst > burst) {
            burst = o->burst;
        }
        if (o->has_crc) {
            has_crc = true;
            crc_start = o->crc_start;
            crc_suffix[0] = o->crc_suffix[0];
            crc_suffix[1] = o->crc_suffix[1];
            crc_suffix_len = o->crc_suffix_len;
            crc_xor = o->crc_xor;
        }
    }

    if (!modified) {
        return;  // already at target: avoid self-reception loop
    }

    if (has_crc) {
        uint8_t buf[CAM_SEQ_MAX_DATA + 2];
        size_t frame_len = can_fd_dlc_to_len(msg->dlc);
        if (frame_len > CAM_SEQ_MAX_DATA) {
            frame_len = CAM_SEQ_MAX_DATA;
        }
        if (crc_start <= frame_len) {
            size_t body = frame_len - crc_start;
            memcpy(buf, msg->data + crc_start, body);
            memcpy(buf + body, crc_suffix, crc_suffix_len);
            uint16_t crc = crc16_ccitt(buf, body + crc_suffix_len) ^ crc_xor;
            msg->data[0] = (uint8_t)(crc & 0xFF);
            msg->data[1] = (uint8_t)(crc >> 8);
        }
    }

    for (uint8_t b = 0; b < burst; b++) {
        can_send_fd(CAN_BUS_1, msg, pdMS_TO_TICKS(2));
        s_overwrites_sent++;
    }
    ESP_LOGD(TAG, "overwrite 0x%03lX x%u", (unsigned long)msg->id, burst);
}

static void apply_overwrites_classical(twai_message_t *msg)
{
    uint32_t elapsed = (uint32_t)((esp_timer_get_time() - s_arm_start_us) / 1000);
    bool modified = false;
    uint8_t burst = 1;
    uint8_t crc_start = 0;
    uint8_t crc_suffix[2] = {0x30, 0x01};
    uint8_t crc_suffix_len = 2;
    uint16_t crc_xor = 0;
    bool has_crc = false;

    for (uint8_t i = 0; i < s_seq.overwrite_count; i++) {
        const cam_seq_overwrite_t *o = &s_seq.overwrites[i];
        if (msg->identifier != o->id) {
            continue;
        }
        if (o->byte_index >= 8) {
            continue;
        }
        uint8_t target = overwrite_value(o, elapsed);
        uint8_t cur = msg->data[o->byte_index] & o->mask;
        if (cur != target) {
            msg->data[o->byte_index] = (msg->data[o->byte_index] & ~o->mask) | target;
            modified = true;
        }
        if (o->burst > burst) {
            burst = o->burst;
        }
        if (o->has_crc) {
            has_crc = true;
            crc_start = o->crc_start;
            crc_suffix[0] = o->crc_suffix[0];
            crc_suffix[1] = o->crc_suffix[1];
            crc_suffix_len = o->crc_suffix_len;
            crc_xor = o->crc_xor;
        }
    }

    if (!modified) {
        return;
    }

    if (has_crc) {
        uint8_t buf[8 + 2];
        size_t frame_len = msg->data_length_code;
        if (frame_len > 8) {
            frame_len = 8;
        }
        if (crc_start <= frame_len) {
            size_t body = frame_len - crc_start;
            memcpy(buf, msg->data + crc_start, body);
            memcpy(buf + body, crc_suffix, crc_suffix_len);
            uint16_t crc = crc16_ccitt(buf, body + crc_suffix_len) ^ crc_xor;
            msg->data[0] = (uint8_t)(crc & 0xFF);
            msg->data[1] = (uint8_t)(crc >> 8);
        }
    }

    for (uint8_t b = 0; b < burst; b++) {
        can_send(CAN_BUS_1, msg, pdMS_TO_TICKS(2));
        s_overwrites_sent++;
    }
    ESP_LOGD(TAG, "overwrite 0x%03lX x%u", (unsigned long)msg->identifier, burst);
}

void cam_seq_fd_hook(can_fd_message_t *msg, can_bus_t bus)
{
    if (!s_armed || bus != CAN_BUS_1) {
        return;
    }
    uint32_t elapsed = (uint32_t)((esp_timer_get_time() - s_arm_start_us) / 1000);
    if (elapsed > s_seq.duration_ms) {
        cam_seq_disarm();
        return;
    }
    fire_due_edges(elapsed);
    apply_overwrites_fd(msg);
}

void cam_seq_classical_hook(twai_message_t *msg, can_bus_t bus)
{
    if (!s_armed || bus != CAN_BUS_1) {
        return;
    }
    uint32_t elapsed = (uint32_t)((esp_timer_get_time() - s_arm_start_us) / 1000);
    if (elapsed > s_seq.duration_ms) {
        cam_seq_disarm();
        return;
    }
    fire_due_edges(elapsed);
    apply_overwrites_classical(msg);
}

/* ------------------------------------------------------------------ */
/* Init                                                                */
/* ------------------------------------------------------------------ */

void cam_seq_init(void)
{
    s_mutex = xSemaphoreCreateMutex();
    memset(&s_seq, 0, sizeof(s_seq));
    s_armed = false;
    s_next_edge = 0;
    ESP_LOGI(TAG, "initialized");
}