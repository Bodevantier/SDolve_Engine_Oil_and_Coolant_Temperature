/**
 ******************************************************************************
 * @file      oil_senders.h
 * @brief     KUS oil pressure and oil temperature sender conversion
 *
 * Circuit (same topology as the coolant channel, one divider per sender):
 *   3.3V_SENSOR_safe
 *        |
 *      R_series (10kΩ)
 *        |
 *        +-----> AIN1 (oil pressure) / AIN2 (oil temperature)
 *        |
 *      Sender (single-wire resistance type, to GND)
 *        |
 *       GND
 *
 * Oil pressure sender: KUS "European resistance" type, 10Ω at 0 bar rising
 * linearly to 184Ω at full scale (10 bar for the standard KUS/VDO M10
 * engine sender). If your sender is a 0-5 bar variant, only
 * OILP_FULL_SCALE_BAR needs to change.
 *
 * Oil temperature sender: KUS temperature senders share the same
 * "European" resistance curve as the KE00106 water sender (~301Ω at 40°C
 * down to ~23Ω at 120°C). The table below is that curve; verify against
 * your sender's datasheet and adjust if it differs.
 *
 *   V = VCC * R_sender / (R_series + R_sender)
 *   R_sender = R_series * V / (VCC - V)
 ******************************************************************************
 */

#ifndef OIL_SENDERS_H
#define OIL_SENDERS_H

#ifdef __cplusplus
extern "C" {
#endif

#define OIL_R_SERIES_OHM    10000.0f  /**< Series resistor per channel (10 kΩ) */
#define OIL_VCC_V           3.3f      /**< Supply voltage (3.3V_SENSOR_safe)   */

/* KUS oil pressure sender calibration ------------------------------------- */
#define OILP_R_AT_ZERO_OHM  10.0f     /**< Sender resistance at 0 bar          */
#define OILP_R_AT_FULL_OHM  184.0f    /**< Sender resistance at full scale     */
#define OILP_FULL_SCALE_BAR 10.0f     /**< Full-scale pressure in bar          */

/** Open-wire detection: a healthy sender never exceeds full-scale resistance
 *  by much; readings above this are treated as a broken sender wire.       */
#define OILP_R_OPEN_OHM     (OILP_R_AT_FULL_OHM * 3.0f)

/* Single-point calibration offsets ----------------------------------------- */
#define OILT_TEMP_OFFSET_C  0.0f      /**< Oil temperature offset in °C        */

/**
 * @brief  Convert ADS1118 voltage reading to oil pressure.
 * @param  voltage_v  Voltage measured at the oil pressure AIN in volts.
 * @param  press_pa   Output: oil pressure in Pascal (N2K PGN 127489 unit).
 * @return 0 on success, 1 if voltage indicates an open/shorted sender.
 */
int OilSender_VoltageToPressure(float voltage_v, float *press_pa);

/**
 * @brief  Convert ADS1118 voltage reading to oil temperature.
 * @param  voltage_v  Voltage measured at the oil temperature AIN in volts.
 * @param  temp_c     Output: oil temperature in degrees Celsius.
 * @return 0 on success, 1 if voltage indicates an open/shorted sender.
 */
int OilSender_VoltageToTemperature(float voltage_v, float *temp_c);

#ifdef __cplusplus
}
#endif

#endif /* OIL_SENDERS_H */
