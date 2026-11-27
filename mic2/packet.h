#ifndef PACKET_H
#define PACKET_H

#include <Arduino.h>

// ============================================================
// PACKET TYPES
// ============================================================

#define PACKET_DATA    1
#define PACKET_ACK     2
#define PACKET_BEACON  3

// ============================================================
// PROTOCOL
// ============================================================

#define PROTOCOL_VERSION 1
// ============================================================
// PQC / SECURE MESSAGING PACKET TYPES
// Header (same style as DATA/ACK):
// [0]TYPE [1]VERSION [2]SRC [3]DST [4]PREV_HOP [5]NEXT_HOP [6]TTL
// ============================================================
#define PACKET_PQC_HELLO      10
#define PACKET_PQC_HELLO_ACK  11
#define PACKET_PQC_PK         12
#define PACKET_PQC_CT         13
#define PACKET_PQC_CHUNK_ACK  14
#define PACKET_PQC_MSG        15
#define PACKET_PQC_MSG_ACK    16

#define PACKET_PQC_FIRST      10
#define PACKET_PQC_LAST       16

#define PQC_HEADER_SIZE        7
#define RX_MAX_SIZE          255
// ============================================================
// DATA / ACK PACKET FORMAT
//
// DATA / ACK:
//
// [0] TYPE
// [1] VERSION
// [2] SOURCE
// [3] DESTINATION
// [4] PREVIOUS_HOP
// [5] NEXT_HOP
// [6] TTL
// [7] SEQ_H
// [8] SEQ_L
// ============================================================

#define DATA_PACKET_SIZE 9
#define ACK_PACKET_SIZE  9

#define DATA_PREV_HOP    4
#define DATA_NEXT_HOP    5
#define DATA_TTL         6

// ============================================================
// BEACON
//
// [0] TYPE
// [1] VERSION
// [2] SENDER
// [3] SEQ_H
// [4] SEQ_L
// [5] NEIGHBOR_COUNT
//
// Repeated:
// [NEIGHBOR_ID]
// [COST]
// ============================================================

#define BEACON_HEADER_SIZE 6
#define BEACON_MAX_SIZE    64

// ============================================================
// BUILD DATA
// ============================================================

uint8_t buildDataPacket(
    uint8_t *buffer,
    uint8_t source,
    uint8_t destination,
    uint8_t previousHop,
    uint8_t nextHop,
    uint8_t ttl,
    uint16_t sequence
)
{
    buffer[0] = PACKET_DATA;
    buffer[1] = PROTOCOL_VERSION;
    buffer[2] = source;
    buffer[3] = destination;
    buffer[4] = previousHop;
    buffer[5] = nextHop;
    buffer[6] = ttl;
    buffer[7] = (sequence >> 8) & 0xFF;
    buffer[8] = sequence & 0xFF;

    return DATA_PACKET_SIZE;
}

// ============================================================
// BUILD ACK
// ============================================================

uint8_t buildAckPacket(
    uint8_t *buffer,
    uint8_t source,
    uint8_t destination,
    uint8_t previousHop,
    uint8_t nextHop,
    uint8_t ttl,
    uint16_t sequence
)
{
    buffer[0] = PACKET_ACK;
    buffer[1] = PROTOCOL_VERSION;
    buffer[2] = source;
    buffer[3] = destination;
    buffer[4] = previousHop;
    buffer[5] = nextHop;
    buffer[6] = ttl;
    buffer[7] = (sequence >> 8) & 0xFF;
    buffer[8] = sequence & 0xFF;

    return ACK_PACKET_SIZE;
}

// ============================================================
// PARSE SEQUENCE
// ============================================================

uint16_t parseSequence(
    const uint8_t *buffer
)
{
    return ((uint16_t)buffer[7] << 8) |
           ((uint16_t)buffer[8]);
}

#endif