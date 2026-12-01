/**
 * @file message_conversions.cpp
 * @brief XRTK SDK 数据到 ROS 原始 GNSS 消息的无状态转换实现。
 * @copyright Copyright (C) 2026, LingAo Robotics, INC.
 */

#include "lingao_gnss_driver/message_conversions.hpp"

#include <cstddef>

namespace lingao::gnss {

void FillN4BinaryHeader(
    rosmsg::N4BinaryHeader &output,
    const lingao::xrtk::UnicoreBinaryHeader &input,
    const char *message_name,
    uint32_t sequence_number) {
    output.message_name = message_name;
    output.message_id = input.message_id;
    output.payload_length = input.length;
    output.sequence_number = sequence_number;
    output.time_reference = input.time_ref;
    output.time_status = input.time_status;
    output.week_number = input.week;
    output.week_milliseconds = input.ms;
    output.protocol_version = input.version;
    output.leap_seconds = input.leap_sec;
    output.output_delay_ms = input.delay_ms;
    output.cpu_idle_percent = input.cpu_idle;
}

double ResolveCarrierFrequencyHz(
    uint8_t gnss_system,
    uint8_t signal_type,
    uint16_t system_frequency) {
    switch (gnss_system) {
        case 0:  // GPS
            switch (signal_type) {
                case 0:
                case 3:
                case 11:
                    return 1575.42e6;
                case 9:
                case 17:
                    return 1227.60e6;
                case 6:
                case 14:
                    return 1176.45e6;
                default:
                    return 0.0;
            }
        case 1: {  // GLONASS
            if (system_frequency > 13) {
                return 0.0;
            }
            const auto channel = static_cast<int>(system_frequency) - 7;
            switch (signal_type) {
                case 0:
                    return 1602.0e6 + channel * 0.5625e6;
                case 5:
                    return 1246.0e6 + channel * 0.4375e6;
                case 6:
                case 7:
                    return 1202.025e6;
                default:
                    return 0.0;
            }
        }
        case 2:  // SBAS
            if (signal_type == 0) return 1575.42e6;
            if (signal_type == 6) return 1176.45e6;
            return 0.0;
        case 3:  // Galileo
            switch (signal_type) {
                case 1:
                case 2:
                    return 1575.42e6;
                case 12:
                    return 1176.45e6;
                case 17:
                    return 1207.14e6;
                case 18:
                case 22:
                    return 1278.75e6;
                default:
                    return 0.0;
            }
        case 4:  // BeiDou
            switch (signal_type) {
                case 0:
                case 4:
                    return 1561.098e6;
                case 8:
                case 23:
                    return 1575.42e6;
                case 5:
                case 13:
                case 17:
                    return 1207.14e6;
                case 12:
                case 28:
                    return 1176.45e6;
                case 6:
                case 21:
                    return 1268.52e6;
                default:
                    return 0.0;
            }
        case 5:  // QZSS
            switch (signal_type) {
                case 0:
                case 1:
                case 3:
                case 4:
                case 11:
                    return 1575.42e6;
                case 6:
                case 14:
                    return 1176.45e6;
                case 17:
                    return 1227.60e6;
                case 21:
                case 27:
                    return 1278.75e6;
                default:
                    return 0.0;
            }
        case 6:  // IRNSS
            if (signal_type == 6 || signal_type == 14) return 1176.45e6;
            return 0.0;
        default:
            return 0.0;
    }
}

void FillRosMessage(const lingao::xrtk::ObsvMData &input, rosmsg::ObsvM &output) {
    output.observation_count = input.observation_count;
    output.observations.clear();
    output.observations.reserve(input.observations.size());
    for (const auto &source : input.observations) {
        rosmsg::ObsvMObservation observation;
        observation.system_frequency = source.system_frequency;
        observation.prn = source.prn;
        observation.system = source.gnss_system;
        observation.signal_type = source.signal_type;
        if (source.gnss_system == rosmsg::ObsvMObservation::SYSTEM_GLONASS &&
            source.system_frequency <= 13) {
            observation.glonass_frequency_channel =
                static_cast<int8_t>(source.system_frequency) - 7;
        }
        observation.carrier_frequency_hz = ResolveCarrierFrequencyHz(
            source.gnss_system, source.signal_type, source.system_frequency);
        observation.pseudorange_m = source.pseudorange_m;
        observation.carrier_phase_cycles = source.carrier_phase_cycles;
        observation.doppler_hz = source.doppler_hz;
        observation.pseudorange_std_m = source.pseudorange_std_m;
        observation.carrier_phase_std_cycles = source.carrier_phase_std_cycles;
        observation.cn0_dbhz = source.cn0_dbhz;
        observation.lock_time_s = source.lock_time_s;
        observation.pseudorange_valid = source.pseudorange_valid;
        observation.carrier_phase_valid = source.carrier_phase_valid;
        observation.l2c_flag = source.l2c_flag;
        observation.tracking_status = source.tracking_status;
        output.observations.push_back(observation);
    }
}

void FillRosMessage(const lingao::xrtk::BestSatData &input, rosmsg::BestSat &output) {
    output.entry_count = input.entry_count;
    output.entries.resize(input.entries.size());
    for (std::size_t i = 0; i < input.entries.size(); ++i) {
        const auto &source = input.entries[i];
        auto &entry = output.entries[i];
        entry.satellite_system = source.satellite_system;
        entry.satellite_id = source.satellite_id;
        entry.status = source.status;
        entry.signal_mask = source.signal_mask;
    }
}

#define COPY_FIELD(name) output.name = input.name

void FillRosMessage(const lingao::xrtk::GpsEphData &input, rosmsg::GpsEph &output) {
    COPY_FIELD(prn); COPY_FIELD(tow_s); COPY_FIELD(health); COPY_FIELD(iode1);
    COPY_FIELD(iode2); COPY_FIELD(week); COPY_FIELD(z_week); COPY_FIELD(toe_s);
    COPY_FIELD(semi_major_axis_m); COPY_FIELD(delta_n_rad_s);
    COPY_FIELD(mean_anomaly_rad); COPY_FIELD(eccentricity);
    COPY_FIELD(argument_of_perigee_rad); COPY_FIELD(cuc_rad); COPY_FIELD(cus_rad);
    COPY_FIELD(crc_m); COPY_FIELD(crs_m); COPY_FIELD(cic_rad); COPY_FIELD(cis_rad);
    COPY_FIELD(inclination_rad); COPY_FIELD(inclination_rate_rad_s);
    COPY_FIELD(ascending_node_longitude_rad); COPY_FIELD(ascending_node_rate_rad_s);
    COPY_FIELD(iodc); COPY_FIELD(toc_s); COPY_FIELD(group_delay_s);
    COPY_FIELD(clock_bias_s); COPY_FIELD(clock_drift_s_s);
    COPY_FIELD(clock_drift_rate_s_s2); COPY_FIELD(anti_spoofing);
    COPY_FIELD(corrected_mean_motion_rad_s); COPY_FIELD(ura_variance_m2);
}

void FillRosMessage(const lingao::xrtk::GloEphData &input, rosmsg::GloEph &output) {
    COPY_FIELD(slot); COPY_FIELD(frequency_channel); COPY_FIELD(satellite_type);
    COPY_FIELD(reference_week); COPY_FIELD(reference_time_ms);
    COPY_FIELD(glonass_gps_offset_s); COPY_FIELD(day_number); COPY_FIELD(issue);
    COPY_FIELD(health); COPY_FIELD(position_x_m); COPY_FIELD(position_y_m);
    COPY_FIELD(position_z_m); COPY_FIELD(velocity_x_m_s); COPY_FIELD(velocity_y_m_s);
    COPY_FIELD(velocity_z_m_s); COPY_FIELD(acceleration_x_m_s2);
    COPY_FIELD(acceleration_y_m_s2); COPY_FIELD(acceleration_z_m_s2);
    COPY_FIELD(clock_offset_s); COPY_FIELD(l2_l1_delay_s);
    COPY_FIELD(relative_frequency_bias); COPY_FIELD(frame_start_time_s);
    COPY_FIELD(technological_parameter); COPY_FIELD(accuracy_index);
    COPY_FIELD(age_days); COPY_FIELD(flags);
}

void FillRosMessage(const lingao::xrtk::BdsEphData &input, rosmsg::BdsEph &output) {
    COPY_FIELD(prn); COPY_FIELD(tow_s); COPY_FIELD(health); COPY_FIELD(aode1);
    COPY_FIELD(aode2); COPY_FIELD(week); COPY_FIELD(z_week); COPY_FIELD(toe_s);
    COPY_FIELD(semi_major_axis_m); COPY_FIELD(delta_n_rad_s);
    COPY_FIELD(mean_anomaly_rad); COPY_FIELD(eccentricity);
    COPY_FIELD(argument_of_perigee_rad); COPY_FIELD(cuc_rad); COPY_FIELD(cus_rad);
    COPY_FIELD(crc_m); COPY_FIELD(crs_m); COPY_FIELD(cic_rad); COPY_FIELD(cis_rad);
    COPY_FIELD(inclination_rad); COPY_FIELD(inclination_rate_rad_s);
    COPY_FIELD(ascending_node_longitude_rad); COPY_FIELD(ascending_node_rate_rad_s);
    COPY_FIELD(aodc); COPY_FIELD(toc_s); COPY_FIELD(tgd1_s); COPY_FIELD(tgd2_s);
    COPY_FIELD(clock_bias_s); COPY_FIELD(clock_drift_s_s);
    COPY_FIELD(clock_drift_rate_s_s2); COPY_FIELD(anti_spoofing);
    COPY_FIELD(corrected_mean_motion_rad_s); COPY_FIELD(ura_variance_m2);
}

void FillRosMessage(const lingao::xrtk::Bd3EphData &input, rosmsg::Bd3Eph &output) {
    COPY_FIELD(prn); COPY_FIELD(health); COPY_FIELD(satellite_type);
    COPY_FIELD(signal_accuracy); COPY_FIELD(iode); COPY_FIELD(iodc); COPY_FIELD(week);
    COPY_FIELD(z_week); COPY_FIELD(tow_s); COPY_FIELD(toe_s);
    COPY_FIELD(semi_major_axis_delta_m); COPY_FIELD(semi_major_axis_rate_m_s);
    COPY_FIELD(delta_n_rad_s); COPY_FIELD(delta_n_rate_rad_s2);
    COPY_FIELD(mean_anomaly_rad); COPY_FIELD(eccentricity);
    COPY_FIELD(argument_of_perigee_rad); COPY_FIELD(cuc_rad); COPY_FIELD(cus_rad);
    COPY_FIELD(crc_m); COPY_FIELD(crs_m); COPY_FIELD(cic_rad); COPY_FIELD(cis_rad);
    COPY_FIELD(inclination_rad); COPY_FIELD(inclination_rate_rad_s);
    COPY_FIELD(ascending_node_longitude_rad); COPY_FIELD(ascending_node_rate_rad_s);
    COPY_FIELD(toc_s); COPY_FIELD(b1c_pilot_group_delay_s);
    COPY_FIELD(b2a_pilot_group_delay_s); COPY_FIELD(b2b_i_group_delay_s);
    COPY_FIELD(b2b_q_group_delay_s); COPY_FIELD(b2a_data_inter_signal_correction_s);
    COPY_FIELD(b1c_data_inter_signal_correction_s); COPY_FIELD(clock_bias_s);
    COPY_FIELD(clock_drift_s_s); COPY_FIELD(clock_drift_rate_s_s2);
    COPY_FIELD(prediction_time_s); COPY_FIELD(orbit_accuracy_index);
    COPY_FIELD(orbit_clock_bias_accuracy_index); COPY_FIELD(clock_frequency_accuracy_index);
    COPY_FIELD(clock_drift_accuracy_index); COPY_FIELD(frequency_type);
}

void FillRosMessage(const lingao::xrtk::GalEphData &input, rosmsg::GalEph &output) {
    COPY_FIELD(satellite_id); COPY_FIELD(fnav_received); COPY_FIELD(inav_received);
    COPY_FIELD(e1b_health); COPY_FIELD(e5a_health); COPY_FIELD(e5b_health);
    COPY_FIELD(e1b_data_validity); COPY_FIELD(e5a_data_validity);
    COPY_FIELD(e5b_data_validity); COPY_FIELD(signal_in_space_accuracy);
    COPY_FIELD(iod_nav); COPY_FIELD(toe_s); COPY_FIELD(sqrt_semi_major_axis_m_sqrt);
    COPY_FIELD(delta_n_rad_s); COPY_FIELD(mean_anomaly_rad); COPY_FIELD(eccentricity);
    COPY_FIELD(argument_of_perigee_rad); COPY_FIELD(cuc_rad); COPY_FIELD(cus_rad);
    COPY_FIELD(crc_m); COPY_FIELD(crs_m); COPY_FIELD(cic_rad); COPY_FIELD(cis_rad);
    COPY_FIELD(inclination_rad); COPY_FIELD(inclination_rate_rad_s);
    COPY_FIELD(ascending_node_longitude_rad); COPY_FIELD(ascending_node_rate_rad_s);
    COPY_FIELD(fnav_toc_s); COPY_FIELD(fnav_clock_bias_s);
    COPY_FIELD(fnav_clock_drift_s_s); COPY_FIELD(fnav_clock_drift_rate_s_s2);
    COPY_FIELD(inav_toc_s); COPY_FIELD(inav_clock_bias_s);
    COPY_FIELD(inav_clock_drift_s_s); COPY_FIELD(inav_clock_drift_rate_s_s2);
    COPY_FIELD(e1_e5a_group_delay_s); COPY_FIELD(e1_e5b_group_delay_s);
}

template <typename InputT, typename OutputT>
void FillKlobucharIon(const InputT &input, OutputT &output) {
    COPY_FIELD(alpha0); COPY_FIELD(alpha1); COPY_FIELD(alpha2); COPY_FIELD(alpha3);
    COPY_FIELD(beta0); COPY_FIELD(beta1); COPY_FIELD(beta2); COPY_FIELD(beta3);
    COPY_FIELD(source_satellite_id); COPY_FIELD(reference_week);
    COPY_FIELD(reference_time_ms);
}

void FillRosMessage(const lingao::xrtk::GpsIonData &input, rosmsg::GpsIon &output) {
    FillKlobucharIon(input, output);
}

void FillRosMessage(const lingao::xrtk::BdsIonData &input, rosmsg::BdsIon &output) {
    FillKlobucharIon(input, output);
}

void FillRosMessage(const lingao::xrtk::Bd3IonData &input, rosmsg::Bd3Ion &output) {
    for (size_t index = 0; index < output.parameters.size(); ++index) {
        output.parameters[index] = input.parameters[index];
    }
}

void FillRosMessage(const lingao::xrtk::GalIonData &input, rosmsg::GalIon &output) {
    COPY_FIELD(alpha0); COPY_FIELD(alpha1); COPY_FIELD(alpha2);
    for (size_t index = 0; index < output.disturbance_flags.size(); ++index) {
        output.disturbance_flags[index] = input.disturbance_flags[index];
    }
}

void FillRosMessage(const lingao::xrtk::GpsUtcData &input, rosmsg::GpsUtc &output) {
    COPY_FIELD(reference_week); COPY_FIELD(reference_time_s); COPY_FIELD(clock_bias_s);
    COPY_FIELD(clock_drift_s_s); COPY_FIELD(future_leap_second_week);
    COPY_FIELD(future_leap_second_day); COPY_FIELD(current_leap_seconds);
    COPY_FIELD(future_leap_seconds); COPY_FIELD(gps_utc_offset_s);
}

void FillRosMessage(const lingao::xrtk::BdsUtcData &input, rosmsg::BdsUtc &output) {
    COPY_FIELD(clock_bias_s); COPY_FIELD(clock_drift_s_s);
    COPY_FIELD(future_leap_second_week); COPY_FIELD(future_leap_second_day);
    COPY_FIELD(current_leap_seconds); COPY_FIELD(future_leap_seconds);
}

void FillRosMessage(const lingao::xrtk::Bd3UtcData &input, rosmsg::Bd3Utc &output) {
    COPY_FIELD(reference_week); COPY_FIELD(reference_time_s); COPY_FIELD(clock_bias_s);
    COPY_FIELD(clock_drift_s_s); COPY_FIELD(clock_drift_rate_s_s2);
    COPY_FIELD(future_leap_second_week); COPY_FIELD(future_leap_second_day);
    COPY_FIELD(current_leap_seconds); COPY_FIELD(future_leap_seconds);
}

void FillRosMessage(const lingao::xrtk::GalUtcData &input, rosmsg::GalUtc &output) {
    COPY_FIELD(clock_bias_s); COPY_FIELD(clock_drift_s_s); COPY_FIELD(current_leap_seconds);
    COPY_FIELD(reference_time_s); COPY_FIELD(reference_week);
    COPY_FIELD(future_leap_second_week); COPY_FIELD(future_leap_second_day);
    COPY_FIELD(future_leap_seconds); COPY_FIELD(galileo_gps_clock_bias_s);
    COPY_FIELD(galileo_gps_clock_drift_s_s); COPY_FIELD(galileo_gps_reference_time_s);
    COPY_FIELD(galileo_gps_reference_week);
}

#undef COPY_FIELD

}  // namespace lingao::gnss
