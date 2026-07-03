/**
 ******************************************************************************
 * @file      ntc_temperature.c
 * @brief     KUS KE00106 water temperature sender lookup
 ******************************************************************************
 */

#include "ntc_temperature.h"

/* KUS KE00106 "Water temperature sensor" curve, from the manufacturer
 * datasheet, sorted by ascending resistance (= descending temperature).
 * The 95°C/45.81Ω point is the sensor's documented alarm threshold. */
typedef struct {
    float r_ohm;
    float t_c;
} ntc_table_point_t;

static const ntc_table_point_t NTC_TABLE[] = {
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
#define NTC_TABLE_LEN (sizeof(NTC_TABLE) / sizeof(NTC_TABLE[0]))

/**
 * @brief  Map sender resistance to temperature via piecewise-linear
 *         interpolation, extrapolating past the table ends using the
 *         slope of the nearest segment (e.g. for a cold engine reading
 *         below the sender's 48°C-rated low end).
 */
static float NTC_InterpolateTemperature(float r_ohm)
{
    if (r_ohm <= NTC_TABLE[0].r_ohm) {
        const ntc_table_point_t *a = &NTC_TABLE[0];
        const ntc_table_point_t *b = &NTC_TABLE[1];
        float slope = (b->t_c - a->t_c) / (b->r_ohm - a->r_ohm);
        return a->t_c + slope * (r_ohm - a->r_ohm);
    }

    if (r_ohm >= NTC_TABLE[NTC_TABLE_LEN - 1].r_ohm) {
        const ntc_table_point_t *a = &NTC_TABLE[NTC_TABLE_LEN - 2];
        const ntc_table_point_t *b = &NTC_TABLE[NTC_TABLE_LEN - 1];
        float slope = (b->t_c - a->t_c) / (b->r_ohm - a->r_ohm);
        return b->t_c + slope * (r_ohm - b->r_ohm);
    }

    for (unsigned int i = 0; i < NTC_TABLE_LEN - 1; i++) {
        const ntc_table_point_t *a = &NTC_TABLE[i];
        const ntc_table_point_t *b = &NTC_TABLE[i + 1];
        if (r_ohm >= a->r_ohm && r_ohm <= b->r_ohm) {
            float frac = (r_ohm - a->r_ohm) / (b->r_ohm - a->r_ohm);
            return a->t_c + frac * (b->t_c - a->t_c);
        }
    }

    return NTC_TABLE[NTC_TABLE_LEN - 1].t_c; /* unreachable */
}

int NTC_VoltageToTemperature(float voltage_v, float *temp_c)
{
    float r_sender;

    /* Guard against an open sender wire (V -> VCC) or a dead short (V -> 0).
     * Normal readings for this low-resistance sender only span a few tens
     * of millivolts, so anything near the supply rails is a wiring fault,
     * not a valid temperature. */
    if (voltage_v <= 0.0f || voltage_v >= NTC_VCC_V) {
        *temp_c = -273.15f;
        return 1;
    }

    r_sender = NTC_R_SERIES_OHM * voltage_v / (NTC_VCC_V - voltage_v);

    *temp_c = NTC_InterpolateTemperature(r_sender) + NTC_TEMP_OFFSET_C;
    return 0;
}
