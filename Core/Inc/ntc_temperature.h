/**
 ******************************************************************************
 * @file      ntc_temperature.h
 * @brief     KUS KE00106 water temperature sender lookup
 *
 * Circuit (from schematic):
 *   3.3V_SENSOR_safe
 *        |
 *      R34 (10kΩ)
 *        |
 *        +-----> AIN0 (ADS1118)
 *        |
 *      Sender (KUS KE00106 water temp, M18x1.5)
 *        |
 *       GND
 *
 * The sender is a single-wire "European resistance" type (the same style
 * VDO sells), NOT a high-resistance electronics-grade 10kΩ thermistor. Its
 * resistance runs from ~301Ω (40°C) down to ~23Ω (120°C) — far lower than
 * the divider (R34 = 10kΩ) was originally sized for, so the signal swing
 * at AIN0 is only a few tens of millivolts. NTC_VoltageToTemperature()
 * still derives R_sender from the divider equation, then maps it to
 * temperature via the table below instead of a Steinhart-Hart/B-parameter
 * fit, since the real sender curve does not follow a clean exponential.
 *
 * Table values are taken directly from the KUS KE00106 datasheet's
 * "Water temperature sensor" resistance curve (manufacturer-supplied,
 * including the documented 95°C/45.81Ω alarm point — see NTC_ALARM_TEMP_C).
 *
 *   V = VCC * R_sender / (R_series + R_sender)
 *   R_sender = R_series * V / (VCC - V)
 ******************************************************************************
 */

#ifndef NTC_TEMPERATURE_H
#define NTC_TEMPERATURE_H

#ifdef __cplusplus
extern "C" {
#endif

#define NTC_R_SERIES_OHM   10000.0f   /**< Series resistor R34 (10 kΩ)      */
#define NTC_VCC_V          3.3f       /**< Supply voltage (3.3V_SENSOR_safe) */

/* Single-point calibration offset — measure actual temp and adjust ----------
 * Example: if code reads 55.0 C but actual is 25.0 C, set offset to -30.0f  */
#define NTC_TEMP_OFFSET_C  0.0f       /**< Calibration offset in °C          */

/** Manufacturer-documented alarm threshold for the KE00106 sender (95°C /
 *  45.81Ω); used to flag the N2K OverTemperature status bit.            */
#define NTC_ALARM_TEMP_C   95.0f

/**
 * @brief  Convert ADS1118 voltage reading to sender temperature.
 * @param  voltage_v  Voltage measured at AIN0 in volts.
 * @param  temp_c     Output: calculated temperature in degrees Celsius.
 * @return 0 on success, 1 if voltage indicates an open/shorted sender.
 */
int NTC_VoltageToTemperature(float voltage_v, float *temp_c);

#ifdef __cplusplus
}
#endif

#endif /* NTC_TEMPERATURE_H */
