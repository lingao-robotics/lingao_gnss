#include <chrono>
#include <cstdint>
#include <cstring>
#include <memory>
#include <thread>
#include <type_traits>
#include <vector>

#include <gtest/gtest.h>
#if defined(LINGAO_GNSS_USE_ROS2)
#include <rclcpp/rclcpp.hpp>
#endif

#include "lingao_gnss_driver/ephemeris_cache.hpp"
#include "lingao_gnss_driver/handlers/obsvm_ros_handler.hpp"
#include "lingao_gnss_driver/handlers/satellite_ros_handlers.hpp"
#include "lingao_gnss_driver/message_conversions.hpp"
#include "lingao_gnss_driver/ros_api.hpp"
#include "lingao_gnss_driver/subscription_query_state.hpp"

namespace lingao::gnss {
namespace {

#define GPS_EPH_FIELDS(X) \
    X(prn) X(tow_s) X(health) X(iode1) X(iode2) X(week) X(z_week) X(toe_s) \
    X(semi_major_axis_m) X(delta_n_rad_s) X(mean_anomaly_rad) X(eccentricity) \
    X(argument_of_perigee_rad) X(cuc_rad) X(cus_rad) X(crc_m) X(crs_m) \
    X(cic_rad) X(cis_rad) X(inclination_rad) X(inclination_rate_rad_s) \
    X(ascending_node_longitude_rad) X(ascending_node_rate_rad_s) X(iodc) \
    X(toc_s) X(group_delay_s) X(clock_bias_s) X(clock_drift_s_s) \
    X(clock_drift_rate_s_s2) X(anti_spoofing) X(corrected_mean_motion_rad_s) \
    X(ura_variance_m2)

#define GLO_EPH_FIELDS(X) \
    X(slot) X(frequency_channel) X(satellite_type) X(reference_week) \
    X(reference_time_ms) X(glonass_gps_offset_s) X(day_number) X(issue) X(health) \
    X(position_x_m) X(position_y_m) X(position_z_m) X(velocity_x_m_s) \
    X(velocity_y_m_s) X(velocity_z_m_s) X(acceleration_x_m_s2) \
    X(acceleration_y_m_s2) X(acceleration_z_m_s2) X(clock_offset_s) \
    X(l2_l1_delay_s) X(relative_frequency_bias) X(frame_start_time_s) \
    X(technological_parameter) X(accuracy_index) X(age_days) X(flags)

#define BDS_EPH_FIELDS(X) \
    X(prn) X(tow_s) X(health) X(aode1) X(aode2) X(week) X(z_week) X(toe_s) \
    X(semi_major_axis_m) X(delta_n_rad_s) X(mean_anomaly_rad) X(eccentricity) \
    X(argument_of_perigee_rad) X(cuc_rad) X(cus_rad) X(crc_m) X(crs_m) \
    X(cic_rad) X(cis_rad) X(inclination_rad) X(inclination_rate_rad_s) \
    X(ascending_node_longitude_rad) X(ascending_node_rate_rad_s) X(aodc) \
    X(toc_s) X(tgd1_s) X(tgd2_s) X(clock_bias_s) X(clock_drift_s_s) \
    X(clock_drift_rate_s_s2) X(anti_spoofing) X(corrected_mean_motion_rad_s) \
    X(ura_variance_m2)

#define BD3_EPH_FIELDS(X) \
    X(prn) X(health) X(satellite_type) X(signal_accuracy) X(iode) X(iodc) X(week) \
    X(z_week) X(tow_s) X(toe_s) X(semi_major_axis_delta_m) \
    X(semi_major_axis_rate_m_s) X(delta_n_rad_s) X(delta_n_rate_rad_s2) \
    X(mean_anomaly_rad) X(eccentricity) X(argument_of_perigee_rad) X(cuc_rad) \
    X(cus_rad) X(crc_m) X(crs_m) X(cic_rad) X(cis_rad) X(inclination_rad) \
    X(inclination_rate_rad_s) X(ascending_node_longitude_rad) \
    X(ascending_node_rate_rad_s) X(toc_s) X(b1c_pilot_group_delay_s) \
    X(b2a_pilot_group_delay_s) X(b2b_i_group_delay_s) X(b2b_q_group_delay_s) \
    X(b2a_data_inter_signal_correction_s) X(b1c_data_inter_signal_correction_s) \
    X(clock_bias_s) X(clock_drift_s_s) X(clock_drift_rate_s_s2) X(prediction_time_s) \
    X(orbit_accuracy_index) X(orbit_clock_bias_accuracy_index) \
    X(clock_frequency_accuracy_index) X(clock_drift_accuracy_index) X(frequency_type)

#define GAL_EPH_FIELDS(X) \
    X(satellite_id) X(fnav_received) X(inav_received) X(e1b_health) X(e5a_health) \
    X(e5b_health) X(e1b_data_validity) X(e5a_data_validity) X(e5b_data_validity) \
    X(signal_in_space_accuracy) X(iod_nav) X(toe_s) X(sqrt_semi_major_axis_m_sqrt) \
    X(delta_n_rad_s) X(mean_anomaly_rad) X(eccentricity) \
    X(argument_of_perigee_rad) X(cuc_rad) X(cus_rad) X(crc_m) X(crs_m) \
    X(cic_rad) X(cis_rad) X(inclination_rad) X(inclination_rate_rad_s) \
    X(ascending_node_longitude_rad) X(ascending_node_rate_rad_s) X(fnav_toc_s) \
    X(fnav_clock_bias_s) X(fnav_clock_drift_s_s) X(fnav_clock_drift_rate_s_s2) \
    X(inav_toc_s) X(inav_clock_bias_s) X(inav_clock_drift_s_s) \
    X(inav_clock_drift_rate_s_s2) X(e1_e5a_group_delay_s) X(e1_e5b_group_delay_s)

#define KLOBUCHAR_FIELDS(X) \
    X(alpha0) X(alpha1) X(alpha2) X(alpha3) X(beta0) X(beta1) X(beta2) X(beta3) \
    X(source_satellite_id) X(reference_week) X(reference_time_ms)

#define GPS_UTC_FIELDS(X) \
    X(reference_week) X(reference_time_s) X(clock_bias_s) X(clock_drift_s_s) \
    X(future_leap_second_week) X(future_leap_second_day) X(current_leap_seconds) \
    X(future_leap_seconds) X(gps_utc_offset_s)

#define BDS_UTC_FIELDS(X) \
    X(clock_bias_s) X(clock_drift_s_s) X(future_leap_second_week) \
    X(future_leap_second_day) X(current_leap_seconds) X(future_leap_seconds)

#define BD3_UTC_FIELDS(X) \
    X(reference_week) X(reference_time_s) X(clock_bias_s) X(clock_drift_s_s) \
    X(clock_drift_rate_s_s2) X(future_leap_second_week) X(future_leap_second_day) \
    X(current_leap_seconds) X(future_leap_seconds)

#define GAL_UTC_FIELDS(X) \
    X(clock_bias_s) X(clock_drift_s_s) X(current_leap_seconds) X(reference_time_s) \
    X(reference_week) X(future_leap_second_week) X(future_leap_second_day) \
    X(future_leap_seconds) X(galileo_gps_clock_bias_s) \
    X(galileo_gps_clock_drift_s_s) X(galileo_gps_reference_time_s) \
    X(galileo_gps_reference_week)

#define ASSIGN_FIELD(name) input.name = static_cast<decltype(input.name)>(++value);
#define EXPECT_FIELD(name) EXPECT_EQ(output.name, input.name);
#define CHECK_CONVERSION(InputType, OutputType, Fields) \
    InputType input{}; \
    int value = 0; \
    Fields(ASSIGN_FIELD) \
    OutputType output{}; \
    FillRosMessage(input, output); \
    Fields(EXPECT_FIELD)

TEST(MessageConversions, MapsN4BinaryHeader) {
    lingao::xrtk::UnicoreBinaryHeader input{};
    input.message_id = 12;
    input.length = 84;
    input.time_ref = 1;
    input.time_status = 160;
    input.week = 1024;
    input.ms = 345678;
    input.version = 0x12345678U;
    input.leap_sec = 18;
    input.delay_ms = 7;
    input.cpu_idle = 65;

    rosmsg::N4BinaryHeader output;
    FillN4BinaryHeader(output, input, "OBSVM", 9);

    EXPECT_EQ(output.message_name, "OBSVM");
    EXPECT_EQ(output.message_id, input.message_id);
    EXPECT_EQ(output.payload_length, input.length);
    EXPECT_EQ(output.sequence_number, 9U);
    EXPECT_EQ(output.time_reference, input.time_ref);
    EXPECT_EQ(output.time_status, input.time_status);
    EXPECT_EQ(output.week_number, input.week);
    EXPECT_EQ(output.week_milliseconds, input.ms);
    EXPECT_EQ(output.protocol_version, input.version);
    EXPECT_EQ(output.leap_seconds, input.leap_sec);
    EXPECT_EQ(output.output_delay_ms, input.delay_ms);
    EXPECT_EQ(output.cpu_idle_percent, input.cpu_idle);
}

TEST(MessageConversions, DecodesObsvMMultipleRecordsAndTrackingStatus) {
    lingao::xrtk::ObsvMHeaderPayload payload_header{2};
    lingao::xrtk::ObsvMRecordPayload records[2]{};
    records[0].system_frequency = 0;
    records[0].prn = 11;
    records[0].pseudorange_m = 21000001.25;
    records[0].carrier_phase_cycles = 123.5;
    records[0].pseudorange_std_raw = 123;
    records[0].carrier_phase_std_raw = 45;
    records[0].doppler_hz = -42.5F;
    records[0].cn0_raw = 4567;
    records[0].lock_time_s = 8.5F;
    records[0].tracking_status = (4U << 16) | (8U << 21) |
        (1U << 12) | (1U << 10) | (1U << 26);
    records[1].system_frequency = 1;
    records[1].prn = 12;

    std::vector<uint8_t> payload(sizeof(payload_header) + sizeof(records));
    std::memcpy(payload.data(), &payload_header, sizeof(payload_header));
    std::memcpy(payload.data() + sizeof(payload_header), records, sizeof(records));

    lingao::xrtk::RawMessage raw;
    raw.SetMessageId(lingao::xrtk::ObsvMHandler::kMessageId);
    raw.SetPayload(std::move(payload));
    lingao::xrtk::ObsvMHandler decoder;
    ASSERT_TRUE(decoder.DecodeBinary(raw));
    ASSERT_EQ(decoder.GetData().observations.size(), 2U);

    rosmsg::ObsvM output;
    FillRosMessage(decoder.GetData(), output);
    ASSERT_EQ(output.observation_count, 2U);
    const auto &observation = output.observations.front();
    EXPECT_EQ(observation.system, rosmsg::ObsvMObservation::SYSTEM_BEIDOU);
    EXPECT_EQ(observation.signal_type, 8U);
    EXPECT_TRUE(observation.pseudorange_valid);
    EXPECT_TRUE(observation.carrier_phase_valid);
    EXPECT_TRUE(observation.l2c_flag);
    EXPECT_DOUBLE_EQ(observation.pseudorange_std_m, 1.23);
    EXPECT_DOUBLE_EQ(observation.carrier_phase_std_cycles, 0.0045);
    EXPECT_DOUBLE_EQ(observation.cn0_dbhz, 45.67);
    EXPECT_DOUBLE_EQ(observation.carrier_frequency_hz, 1575.42e6);
    EXPECT_EQ(observation.tracking_status, records[0].tracking_status);
}

TEST(MessageConversions, PreservesEmptyObsvMEpoch) {
    lingao::xrtk::ObsvMHeaderPayload payload{0};
    lingao::xrtk::RawMessage raw;
    raw.SetMessageId(lingao::xrtk::ObsvMHandler::kMessageId);
    raw.SetPayload(reinterpret_cast<const uint8_t *>(&payload), sizeof(payload));
    lingao::xrtk::ObsvMHandler decoder;
    ASSERT_TRUE(decoder.DecodeBinary(raw));
    rosmsg::ObsvM output;
    FillRosMessage(decoder.GetData(), output);
    EXPECT_EQ(output.observation_count, 0U);
    EXPECT_TRUE(output.observations.empty());
}

TEST(MessageConversions, RejectsWrongIdAndTruncatedObsvM) {
    ObsvMRosHandler handler;
    lingao::xrtk::UnicoreBinaryHeader header{};
    header.message_id = lingao::xrtk::ObsvMHandler::kMessageId;
    header.length = 4;
    lingao::xrtk::ObsvMHeaderPayload payload{0};
    lingao::xrtk::RawMessage wrong_id;
    wrong_id.SetMessageId(999);
    wrong_id.SetBinaryHeader(header);
    wrong_id.SetPayload(reinterpret_cast<const uint8_t *>(&payload), sizeof(payload));
    EXPECT_FALSE(handler.DecodeBinary(wrong_id));

    header.length = 3;
    lingao::xrtk::RawMessage truncated;
    truncated.SetMessageId(lingao::xrtk::ObsvMHandler::kMessageId);
    truncated.SetBinaryHeader(header);
    const uint8_t short_payload[3]{};
    truncated.SetPayload(short_payload, sizeof(short_payload));
    EXPECT_FALSE(handler.DecodeBinary(truncated));
}

TEST(MessageConversions, ResolvesKnownFrequenciesAndKeepsUnknownSignals) {
    EXPECT_DOUBLE_EQ(ResolveCarrierFrequencyHz(0, 0, 0), 1575.42e6);
    EXPECT_DOUBLE_EQ(ResolveCarrierFrequencyHz(1, 0, 0), 1598.0625e6);
    EXPECT_DOUBLE_EQ(ResolveCarrierFrequencyHz(1, 5, 13), 1248.625e6);
    EXPECT_DOUBLE_EQ(ResolveCarrierFrequencyHz(2, 6, 0), 1176.45e6);
    EXPECT_DOUBLE_EQ(ResolveCarrierFrequencyHz(3, 17, 0), 1207.14e6);
    EXPECT_DOUBLE_EQ(ResolveCarrierFrequencyHz(4, 6, 0), 1268.52e6);
    EXPECT_DOUBLE_EQ(ResolveCarrierFrequencyHz(5, 17, 0), 1227.60e6);
    EXPECT_DOUBLE_EQ(ResolveCarrierFrequencyHz(6, 14, 0), 1176.45e6);
    EXPECT_DOUBLE_EQ(ResolveCarrierFrequencyHz(0, 31, 0), 0.0);
    EXPECT_DOUBLE_EQ(ResolveCarrierFrequencyHz(1, 0, 14), 0.0);
    EXPECT_DOUBLE_EQ(ResolveCarrierFrequencyHz(7, 0, 0), 0.0);
}

TEST(MessageConversions, MapsEveryEphemerisField) {
    { CHECK_CONVERSION(lingao::xrtk::GpsEphData, rosmsg::GpsEph, GPS_EPH_FIELDS); }
    { CHECK_CONVERSION(lingao::xrtk::GloEphData, rosmsg::GloEph, GLO_EPH_FIELDS); }
    { CHECK_CONVERSION(lingao::xrtk::BdsEphData, rosmsg::BdsEph, BDS_EPH_FIELDS); }
    { CHECK_CONVERSION(lingao::xrtk::Bd3EphData, rosmsg::Bd3Eph, BD3_EPH_FIELDS); }
    { CHECK_CONVERSION(lingao::xrtk::GalEphData, rosmsg::GalEph, GAL_EPH_FIELDS); }
}

TEST(MessageConversions, MapsEveryIonAndUtcField) {
    { CHECK_CONVERSION(lingao::xrtk::GpsIonData, rosmsg::GpsIon, KLOBUCHAR_FIELDS); }
    { CHECK_CONVERSION(lingao::xrtk::BdsIonData, rosmsg::BdsIon, KLOBUCHAR_FIELDS); }
    {
        lingao::xrtk::Bd3IonData input{};
        lingao::xrtk::GalIonData gal_input{};
        for (size_t i = 0; i < 9; ++i) input.parameters[i] = static_cast<float>(i + 1);
        for (size_t i = 0; i < 5; ++i) gal_input.disturbance_flags[i] = i + 1;
        gal_input.alpha0 = 1.0; gal_input.alpha1 = 2.0; gal_input.alpha2 = 3.0;
        rosmsg::Bd3Ion output;
        rosmsg::GalIon gal_output;
        FillRosMessage(input, output);
        FillRosMessage(gal_input, gal_output);
        for (size_t i = 0; i < 9; ++i) EXPECT_EQ(output.parameters[i], input.parameters[i]);
        for (size_t i = 0; i < 5; ++i) {
            EXPECT_EQ(gal_output.disturbance_flags[i], gal_input.disturbance_flags[i]);
        }
        EXPECT_EQ(gal_output.alpha0, gal_input.alpha0);
        EXPECT_EQ(gal_output.alpha1, gal_input.alpha1);
        EXPECT_EQ(gal_output.alpha2, gal_input.alpha2);
    }
    { CHECK_CONVERSION(lingao::xrtk::GpsUtcData, rosmsg::GpsUtc, GPS_UTC_FIELDS); }
    { CHECK_CONVERSION(lingao::xrtk::BdsUtcData, rosmsg::BdsUtc, BDS_UTC_FIELDS); }
    { CHECK_CONVERSION(lingao::xrtk::Bd3UtcData, rosmsg::Bd3Utc, BD3_UTC_FIELDS); }
    { CHECK_CONVERSION(lingao::xrtk::GalUtcData, rosmsg::GalUtc, GAL_UTC_FIELDS); }
}

TEST(MessageConversions, UsesN4OnChangedCommandWithoutPortOrLogPrefix) {
    GpsEphRosHandler handler;
    handler.SetRequestMode(lingao::xrtk::RequestMode::OnChanged);
    EXPECT_EQ(handler.MakeConfigCommand(), "GPSEPHB ONCHANGED\r\n");
}

TEST(SubscriptionQueryStateTest, QueriesOnceForEachSubscriberIncrease) {
    SubscriptionQueryState state;
    const auto start = SubscriptionQueryState::Clock::time_point{};
    size_t query_count = 0;
    auto successful_query = [&query_count]() {
        ++query_count;
        return true;
    };

    state.UpdateSubscriptionCount(1);
    EXPECT_TRUE(state.TryQuery(true, start, successful_query));
    EXPECT_EQ(query_count, 1U);
    EXPECT_EQ(state.PendingQueries(), 0U);
    EXPECT_FALSE(state.TryQuery(true, start + std::chrono::seconds(2), successful_query));

    state.UpdateSubscriptionCount(2);
    EXPECT_TRUE(state.TryQuery(
        true, start + std::chrono::seconds(2), successful_query));
    EXPECT_EQ(query_count, 2U);
    EXPECT_EQ(state.PendingQueries(), 0U);
}

TEST(SubscriptionQueryStateTest, WaitsForRunningAndRateLimitsFailedQuery) {
    SubscriptionQueryState state;
    const auto start = SubscriptionQueryState::Clock::time_point{};
    size_t query_count = 0;
    auto failed_query = [&query_count]() {
        ++query_count;
        return false;
    };

    state.UpdateSubscriptionCount(1);
    EXPECT_FALSE(state.TryQuery(false, start, failed_query));
    EXPECT_EQ(query_count, 0U);
    EXPECT_TRUE(state.TryQuery(true, start, failed_query));
    EXPECT_EQ(query_count, 1U);
    EXPECT_EQ(state.PendingQueries(), 1U);
    EXPECT_FALSE(state.TryQuery(
        true, start + std::chrono::milliseconds(999), failed_query));
    EXPECT_EQ(query_count, 1U);
    EXPECT_TRUE(state.TryQuery(
        true, start + std::chrono::seconds(1), failed_query));
    EXPECT_EQ(query_count, 2U);
}

#if defined(LINGAO_GNSS_USE_ROS2)
TEST(Ros2Publishers, ApplyRequestedQosAndServeLateSubscriber) {
    if (!rclcpp::ok()) {
        rclcpp::init(0, nullptr);
    }
    auto publisher_node = std::make_shared<rclcpp::Node>("gnss_qos_publisher_test");
    auto subscriber_node = std::make_shared<rclcpp::Node>("gnss_qos_subscriber_test");

    auto sensor_publisher = CreateSensorPublisher<rosmsg::ObsvM>(
        publisher_node.get(), "qos_obsvm", 5);
    EXPECT_EQ(sensor_publisher->get_actual_qos().reliability(),
              rclcpp::ReliabilityPolicy::BestEffort);
    EXPECT_EQ(sensor_publisher->get_actual_qos().durability(),
              rclcpp::DurabilityPolicy::Volatile);
    EXPECT_EQ(sensor_publisher->get_actual_qos().depth(), 5U);

    auto eph_publisher = CreateTransientLocalPublisher<rosmsg::GpsEph>(
        publisher_node.get(), "qos_gpseph", 256);
    EXPECT_EQ(eph_publisher->get_actual_qos().reliability(),
              rclcpp::ReliabilityPolicy::Reliable);
    EXPECT_EQ(eph_publisher->get_actual_qos().durability(),
              rclcpp::DurabilityPolicy::TransientLocal);
    EXPECT_EQ(eph_publisher->get_actual_qos().depth(), 256U);

    rosmsg::GpsEph sent;
    sent.prn = 23;
    eph_publisher->publish(sent);

    uint32_t received_prn = 0;
    auto qos = rclcpp::QoS(rclcpp::KeepLast(256)).reliable().transient_local();
    auto subscription = subscriber_node->create_subscription<rosmsg::GpsEph>(
        "qos_gpseph", qos,
        [&received_prn](const rosmsg::GpsEph::SharedPtr message) {
            received_prn = message->prn;
        });
    (void)subscription;

    rclcpp::executors::SingleThreadedExecutor executor;
    executor.add_node(publisher_node);
    executor.add_node(subscriber_node);
    const auto deadline = std::chrono::steady_clock::now() + std::chrono::seconds(2);
    while (received_prn == 0 && std::chrono::steady_clock::now() < deadline) {
        executor.spin_some();
        std::this_thread::sleep_for(std::chrono::milliseconds(10));
    }
    EXPECT_EQ(received_prn, 23U);
}

TEST(EphemerisCacheTest, PublishesLatestDeterministicSnapshotToLateSubscriber) {
    if (!rclcpp::ok()) {
        rclcpp::init(0, nullptr);
    }
    auto publisher_node = std::make_shared<rclcpp::Node>("ephemeris_cache_publisher_test");
    auto subscriber_node = std::make_shared<rclcpp::Node>("ephemeris_cache_subscriber_test");

    EphemerisCache cache;
    cache.Initialize(publisher_node.get(), "ephemeris_snapshot_test", "gnss");

    rosmsg::GpsEph gps;
    gps.prn = 8;
    gps.iode1 = 1;
    cache.Update(gps);
    gps.iode1 = 2;
    cache.Update(gps);

    rosmsg::GloEph glonass;
    glonass.slot = 7;
    cache.Update(glonass);

    rosmsg::BdsEph bds2;
    bds2.prn = 19;
    cache.Update(bds2);

    rosmsg::Bd3Eph bds3;
    bds3.prn = 22;
    bds3.frequency_type = 1;
    bds3.iode = 10;
    cache.Update(bds3);
    bds3.frequency_type = 2;
    bds3.iode = 20;
    cache.Update(bds3);
    bds3.frequency_type = 1;
    bds3.iode = 11;
    cache.Update(bds3);

    rosmsg::GalEph galileo;
    galileo.satellite_id = 12;
    cache.Update(galileo);

    rosmsg::EphemerisSnapshot::SharedPtr received;
    auto qos = rclcpp::QoS(rclcpp::KeepLast(1)).reliable().transient_local();
    auto subscription = subscriber_node->create_subscription<rosmsg::EphemerisSnapshot>(
        "ephemeris_snapshot_test", qos,
        [&received](const rosmsg::EphemerisSnapshot::SharedPtr message) {
            received = message;
        });
    (void)subscription;

    rclcpp::executors::SingleThreadedExecutor executor;
    executor.add_node(publisher_node);
    executor.add_node(subscriber_node);
    const auto deadline = std::chrono::steady_clock::now() + std::chrono::seconds(2);
    while (!received && std::chrono::steady_clock::now() < deadline) {
        executor.spin_some();
        std::this_thread::sleep_for(std::chrono::milliseconds(10));
    }

    ASSERT_TRUE(received);
    EXPECT_EQ(received->header.frame_id, "gnss");
    ASSERT_EQ(received->gps.size(), 1U);
    EXPECT_EQ(received->gps.front().prn, 8U);
    EXPECT_EQ(received->gps.front().iode1, 2U);
    ASSERT_EQ(received->glonass.size(), 1U);
    EXPECT_EQ(received->glonass.front().slot, 7U);
    ASSERT_EQ(received->bds2.size(), 1U);
    EXPECT_EQ(received->bds2.front().prn, 19U);
    ASSERT_EQ(received->bds3.size(), 2U);
    EXPECT_EQ(received->bds3[0].frequency_type, 1U);
    EXPECT_EQ(received->bds3[0].iode, 11U);
    EXPECT_EQ(received->bds3[1].frequency_type, 2U);
    EXPECT_EQ(received->bds3[1].iode, 20U);
    ASSERT_EQ(received->galileo.size(), 1U);
    EXPECT_EQ(received->galileo.front().satellite_id, 12U);
}
#endif

#undef CHECK_CONVERSION
#undef EXPECT_FIELD
#undef ASSIGN_FIELD
#undef GAL_UTC_FIELDS
#undef BD3_UTC_FIELDS
#undef BDS_UTC_FIELDS
#undef GPS_UTC_FIELDS
#undef KLOBUCHAR_FIELDS
#undef GAL_EPH_FIELDS
#undef BD3_EPH_FIELDS
#undef BDS_EPH_FIELDS
#undef GLO_EPH_FIELDS
#undef GPS_EPH_FIELDS

}  // namespace
}  // namespace lingao::gnss
