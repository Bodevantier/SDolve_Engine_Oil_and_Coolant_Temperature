/**
 ******************************************************************************
 * @file      oil_senders.c
 * @brief     KUS oil pressure and oil temperature sender conversion
 ******************************************************************************
 */

#include "oil_senders.h"

/* KUS "European" temperature sender curve, same style as the KE00106 water
 * sender (see ntc_temperature.c), sorted by ascending resistance. Verify
 * against the oil sender's datasheet and adjust if your part differs. */
typedef struct {
    float r_ohm;
    float t_c;
} oilt_table_point_t;

static const oilt_table_point_t OILT_TABLE[] = {
    { 22.94f,  120.0f },
    { 29.96f,  110.0f },
    { 39.6f,   100.0f },
    { 45.81f,   95.0f },
    { 53.19f,   90.0f },
    { 72.54f,   80.0f },
    { 100.6f,   70.0f },
    { 141.8f,   60.0f },
    { 204.7f,   50.0f },
    { 300.8f,   40.0f },
};
#define OILT_TABLE_LEN (sizeof(OILT_TABLE) / sizeof(OILT_TABLE[0]))

/* Divider equation shared by both senders; returns 1 on a rail-level
 * reading (open sender wire pulls the AIN to VCC, dead short to 0 V). */
static int SenderResistance(float voltage_v, float *r_ohm)
{
    if (voltage_v <= 0.0f || voltage_v >= OIL_VCC_V) {
        return 1;
    }
    *r_ohm = OIL_R_SERIES_OHM * voltage_v / (OIL_VCC_V - voltage_v);
    return 0;
}

int OilSender_VoltageToPressure(float voltage_v, float *press_pa)
{
    float r_sender;
    float frac;

    if (SenderResistance(voltage_v, &r_sender) != 0 ||
        r_sender >= OILP_R_OPEN_OHM) {
        *press_pa = 0.0f;
        return 1;
    }

    /* Linear sender: R rises from OILP_R_AT_ZERO_OHM (0 bar) to
     * OILP_R_AT_FULL_OHM (full scale). Clamp below zero so a sender
     * sitting a few ohms under its rated floor still reads 0 bar. */
    frac = (r_sender - OILP_R_AT_ZERO_OHM)
         / (OILP_R_AT_FULL_OHM - OILP_R_AT_ZERO_OHM);
    if (frac < 0.0f) { frac = 0.0f; }
    if (frac > 1.0f) { frac = 1.0f; }

    *press_pa = frac * OILP_FULL_SCALE_BAR * 100000.0f; /* bar -> Pascal */
    return 0;
}

static float OILT_Interpolate(float r_ohm)
{
    if (r_ohm <= OILT_TABLE[0].r_ohm) {
        const oilt_table_point_t *a = &OILT_TABLE[0];
        const oilt_table_point_t *b = &OILT_TABLE[1];
        float slope = (b->t_c - a->t_c) / (b->r_ohm - a->r_ohm);
        return a->t_c + slope * (r_ohm - a->r_ohm);
    }

    if (r_ohm >= OILT_TABLE[OILT_TABLE_LEN - 1].r_ohm) {
        const oilt_table_point_t *a = &OILT_TABLE[OILT_TABLE_LEN - 2];
        const oilt_table_point_t *b = &OILT_TABLE[OILT_TABLE_LEN - 1];
        float slope = (b->t_c - a->t_c) / (b->r_ohm - a->r_ohm);
        return b->t_c + slope * (r_ohm - b->r_ohm);
    }

    for (unsigned int i = 0; i < OILT_TABLE_LEN - 1; i++) {
        const oilt_table_point_t *a = &OILT_TABLE[i];
        const oilt_table_point_t *b = &OILT_TABLE[i + 1];
        if (r_ohm >= a->r_ohm && r_ohm <= b->r_ohm) {
            float frac = (r_ohm - a->r_ohm) / (b->r_ohm - a->r_ohm);
            return a->t_c + frac * (b->t_c - a->t_c);
        }
    }

    return OILT_TABLE[OILT_TABLE_LEN - 1].t_c; /* unreachable */
}

int OilSender_VoltageToTemperature(float voltage_v, float *temp_c)
{
    float r_sender;

    if (SenderResistance(voltage_v, &r_sender) != 0) {
        *temp_c = -273.15f;
        return 1;
    }

    *temp_c = OILT_Interpolate(r_sender) + OILT_TEMP_OFFSET_C;
    return 0;
}
