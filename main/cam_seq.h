/*
 * cam_seq.h - programmable camera-view transition replay for ADAS_PARK.
 *
 * Replays a captured Park<->Drive transition on bus 1 (E-CAN FD) using the
 * ironiq "RX-triggered overwrite" scheme for continuously-broadcast frames,
 * plus timer-fired edge frames for the one-shot markers.
 *
 * Two kinds of entries:
 *
 *   overwrite  - a continuously-broadcast frame (0x130/0x175/0x035/0x15A)
 *                whose owner wins arbitration against any timer-fired copy.
 *                On every received frame of this ID we modify a copy in place
 *                (set a masked field, recompute CRC-16/CCITT-FALSE) and
 *                immediately re-send it, riding the gap before the owner's
 *                next transmission. This is the only scheme that beats a
 *                50-100 Hz broadcaster.
 *
 *   edge       - a one-shot frame (0x3FF shift-edge, 0x4D9 front-menu) that
 *                is silent in steady state, so it can be fired directly at
 *                its captured relative time offset.
 *
 * The sequence is uploaded as JSON over HTTP (see cam_seq_load_json), armed
 * and disarmed over HTTP, and documented in the schema below.
 *
 * JSON schema (uploaded to POST /cam_seq):
 * {
 *   "duration_ms": 6000,
 *   "overwrites": [
 *     {"id":"0x130","byte":8,"mask":"0xFF","value":"0x04","crc_xor":"0x041D"},
 *     {"id":"0x175","byte":16,"mask":"0xFF","value":"0x0F","crc_xor":"0x73A4"}
 *   ],
 *   "edges": [
 *     {"t_ms":0,"id":"0x3FF","fd":false,"data":"2220010000000000"},
 *     {"t_ms":4784,"id":"0x4D9","fd":true,"data":"FFFFFFFF7F16FFFF"}
 *   ]
 * }
 *
 *   duration_ms   total replay window; overwrites stay active for this long.
 *   overwrites[]  RX-triggered in-place modifications.
 *     id          CAN ID (hex string or decimal).
 *     byte        zero-based byte index to modify.
 *     mask        bit mask selecting the field (default 0xFF).
 *     value       new field bits, already in position (default 0).
 *     stages[]    optional time-varying values: [{t_ms, value}, ...]. When
 *                 present, the overwrite applies the last stage whose t_ms
 *                 <= elapsed since arm; otherwise it applies `value`.
 *     crc_xor     CRC-16/CCITT-FALSE XOR constant (hex). Omit to skip CRC.
 *     crc_start   CRC over data[crc_start:] (default 2).
 *     crc_suffix  two hex bytes appended before CRC (default "3001").
 *     burst       copies to TX per received frame (default 1). For a
 *                 continuously-broadcast frame whose owner re-asserts the
 *                 old value every period, burst>1 floods the gap so the
 *                 receiver's debounce sees consecutive spoofed values.
 *   edges[]       one-shot frames fired at their offset.
 *     t_ms        relative time in milliseconds from arm.
 *     id          CAN ID.
 *     fd          true for CAN-FD, false for classical.
 *     data        payload hex string (even length, <= 64 bytes).
 *
 * The CRC-16/CCITT-FALSE model (poly 0x1021, init 0, no reflection) over
 * data[crc_start:] + crc_suffix, XOR crc_xor, stored little-endian in
 * data[0:2], reproduces every sampled gear/status frame.
 */

#pragma once

#include <stdint.h>
#include <stdbool.h>
#include "can.h"

#define CAM_SEQ_MAX_OVERWRITES 16
#define CAM_SEQ_MAX_EDGES      64
#define CAM_SEQ_MAX_DATA       64
#define CAM_SEQ_MAX_STAGES     8

/* A time-varying target value for a staged overwrite. The overwrite applies
 * the value of the last stage whose t_ms <= elapsed since arm. */
typedef struct {
    uint32_t t_ms;
    uint8_t  value;
} cam_seq_stage_t;

typedef struct {
    uint32_t id;
    uint8_t  byte_index;
    uint8_t  mask;
    uint8_t  value;              /* default/final value (used when no stages) */
    uint8_t  stage_count;        /* 0 => fixed value; >0 => staged */
    uint8_t  burst;              /* copies to TX per RX (default 1) */
    cam_seq_stage_t stages[CAM_SEQ_MAX_STAGES];
    bool     has_crc;
    uint8_t  crc_start;
    uint8_t  crc_suffix[2];
    uint8_t  crc_suffix_len;
    uint16_t crc_xor;
} cam_seq_overwrite_t;

typedef struct {
    uint32_t t_ms;
    uint32_t id;
    bool     fd;
    uint8_t  dlc;
    uint8_t  data[CAM_SEQ_MAX_DATA];
} cam_seq_edge_t;

typedef struct {
    uint32_t duration_ms;
    uint8_t  overwrite_count;
    uint8_t  edge_count;
    cam_seq_overwrite_t overwrites[CAM_SEQ_MAX_OVERWRITES];
    cam_seq_edge_t      edges[CAM_SEQ_MAX_EDGES];
} cam_seq_t;

void cam_seq_init(void);

/* Load a sequence. Only allowed while disarmed; returns false if armed. */
bool cam_seq_load(const cam_seq_t *seq);

/* Parse and load a JSON sequence (cJSON). Returns false on parse error. */
bool cam_seq_load_json(const char *json, size_t len);

bool cam_seq_arm(void);
bool cam_seq_disarm(void);
bool cam_seq_is_armed(void);

/* Snapshot status for the HTTP status endpoint. */
void cam_seq_get_status(bool *armed, uint32_t *duration_ms,
                        uint32_t *elapsed_ms, uint8_t *overwrite_count,
                        uint8_t *edge_count);

/* Counters of frames actually transmitted since the last arm. */
void cam_seq_get_fired(uint32_t *overwrites_sent, uint32_t *edges_sent);

/* RX hooks. cam_seq_fd_hook is called from can_fd_rx_task for every FD frame;
 * cam_seq_classical_hook from can_rx_task for every classical frame. */
void cam_seq_fd_hook(can_fd_message_t *msg, can_bus_t bus);
void cam_seq_classical_hook(twai_message_t *msg, can_bus_t bus);