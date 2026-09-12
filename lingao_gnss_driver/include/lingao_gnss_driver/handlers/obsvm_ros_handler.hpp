/**
 * @file obsvm_ros_handler.hpp
 * @brief OBSVM (ID:12) ROS Handler。
 * @copyright Copyright (C) 2026, LingAo Robotics, INC.
 */

#pragma once

#include <cstdint>
#include <memory>

#include "lingao_gnss_driver/handlers/ros_handler_base.hpp"
#include "lingao_gnss_driver/ros_msgs.hpp"
#include "lingao_xrtk_sdk/handlers/observation/ObsvMHandler.hpp"

namespace lingao::gnss {

class ObsvMRosHandler : public RosHandlerBase {
public:
    uint16_t GetMessageId() const override {
        return lingao::xrtk::ObsvMHandler::kMessageId;
    }

    const std::string &GetMessageName() const override {
        static const std::string name = lingao::xrtk::ObsvMHandler::kMessageName;
        return name;
    }

    bool DecodeBinary(const lingao::xrtk::RawMessage &msg) override;

    void Initialize(
        RosNodeBase *node,
        std::shared_ptr<StdMsgAdapter> std_adapter,
        std::shared_ptr<NtripModule> ntrip) override;

private:
    RosNodeBase *m_node = nullptr;
    lingao::xrtk::ObsvMHandler m_decoder;
    RosPublisher<rosmsg::ObsvM> m_publisher;
    uint32_t m_sequence = 0;
};

}  // namespace lingao::gnss
