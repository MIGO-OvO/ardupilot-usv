#include "Rover.h"
#include <AP_HAL/utility/sparse-endian.h>

#if AP_SCRIPTING_ENABLED

namespace {
constexpr uint16_t sampling_message_type = 31021;
constexpr uint8_t sampling_version = 1;
constexpr uint32_t settle_ms = 3000;
constexpr uint32_t settle_timeout_ms = 30000;
constexpr uint32_t request_timeout_ms = 10000;
constexpr uint32_t payload_timeout_ms = 3000;
constexpr uint32_t owner_timeout_ms = 5000;
constexpr float quiet_radius_mult = 2.0f;
constexpr float quiet_radius_offset_m = 1.0f;
constexpr float bailout_radius_mult = 3.5f;
constexpr float bailout_radius_margin_m = 2.0f;
constexpr float abort_radius_mult = 4.5f;
constexpr float abort_radius_margin_m = 2.0f;
}

void ModeAuto::start_usv_sampling()
{
    usv_sample = {};
    nav_scripting.done = false;
    AP_Mission::Mission_Command wp;
    const uint16_t seq = mission.get_prev_nav_cmd_index();
    if (!hal.util->get_soft_armed() || !rover.is_boat() || seq == 0 ||
        !mission.read_cmd_from_storage(seq, wp) || wp.id != MAV_CMD_NAV_WAYPOINT ||
        !rover.mode_loiter.enter()) {
        stop_usv_sampling("USV: sampling needs boat, position and waypoint");
        return;
    }
    if (!check_trigger()) {
        stop_usv_sampling("USV: sampling AUTO trigger off");
        return;
    }
    if (!hal.util->get_random_vals(reinterpret_cast<uint8_t *>(&usv_sample.token),
                                   sizeof(usv_sample.token)) || usv_sample.token == 0) {
        stop_usv_sampling("USV: cannot allocate sampling identity");
        return;
    }
    usv_sample.waypoint = wp.content.location;
    usv_sample.waypoint.sanitize(rover.current_loc);
    usv_sample.waypoint_seq = seq;
    for (uint16_t i = 1; i < seq; i++) {
        if (mission.read_cmd_from_storage(i, wp) && wp.id == MAV_CMD_NAV_WAYPOINT) {
            usv_sample.waypoint_index++;
        }
    }
    if (++nav_scripting.id == 0) {
        ++nav_scripting.id;
    }
    nav_scripting.start_ms = AP_HAL::millis();
    rover.mode_loiter.set_target(usv_sample.waypoint);
    rover.mode_loiter.set_sampling_phase(ModeLoiter::SamplingPhase::Settle);
    _submode = SubMode::Sampling;
    GCS_SEND_TEXT(MAV_SEVERITY_INFO, "USV: settling at sampling WP %u", seq);
}

bool ModeAuto::send_usv_sampling(SampleMessage type) const
{
    mavlink_v2_extension_t packet {};
    packet.message_type = sampling_message_type;
    packet.target_system = mavlink_system.sysid;
    packet.target_component = MAV_COMP_ID_ONBOARD_COMPUTER;
    packet.payload[0] = sampling_version;
    packet.payload[1] = uint8_t(type);
    put_le32_ptr(&packet.payload[2], uint32_t(usv_sample.token));
    put_le32_ptr(&packet.payload[6], uint32_t(usv_sample.token >> 32));
    put_le16_ptr(&packet.payload[10], nav_scripting.id);
    put_le16_ptr(&packet.payload[12], usv_sample.waypoint_seq);
    put_le16_ptr(&packet.payload[14], usv_sample.waypoint_index);
    if (type == SampleMessage::Offer) {
        gcs().send_to_active_channels(MAVLINK_MSG_ID_V2_EXTENSION, reinterpret_cast<const char *>(&packet));
        return true;
    }
    auto *link = usv_sample.reply_link;
    if (!link || !link->check_payload_size(MAVLINK_MSG_ID_V2_EXTENSION_LEN)) {
        return false;
    }
    mavlink_msg_v2_extension_send_struct(link->get_chan(), &packet);
    return true;
}

bool ModeAuto::handle_usv_sampling_message(const mavlink_message_t &msg, GCS_MAVLINK &link)
{
    mavlink_v2_extension_t packet;
    mavlink_msg_v2_extension_decode(&msg, &packet);
    if (packet.message_type != sampling_message_type) {
        return false;
    }
    if (packet.target_system != mavlink_system.sysid || packet.target_component != MAV_COMP_ID_AUTOPILOT1 ||
        msg.sysid != mavlink_system.sysid || msg.compid != MAV_COMP_ID_ONBOARD_COMPUTER ||
        rover.control_mode != this || _submode != SubMode::Sampling || nav_scripting.done ||
        packet.payload[0] != sampling_version ||
        usv_sample.token != (uint64_t(le32toh_ptr(&packet.payload[6])) << 32 | le32toh_ptr(&packet.payload[2])) ||
        le16toh_ptr(&packet.payload[10]) != nav_scripting.id ||
        le16toh_ptr(&packet.payload[12]) != usv_sample.waypoint_seq ||
        le16toh_ptr(&packet.payload[14]) != usv_sample.waypoint_index) {
        return true;
    }
    const auto type = SampleMessage(packet.payload[1]);
    if (type == SampleMessage::Ready && usv_sample.offer_sent_ms != 0 && usv_sample.start_sent_ms == 0) {
        usv_sample.reply_link = &link;
    }
    if (usv_sample.start_sent_ms == 0) {
        return true;
    }
    switch (type) {
    case SampleMessage::Accepted:
        usv_sample.owner_seen_ms = AP_HAL::millis();
        break;
    case SampleMessage::Done:
    case SampleMessage::Skip:
        nav_scripting.done = true;
        break;
    case SampleMessage::FailedLoiter:
    case SampleMessage::FailedHold:
        // This result comes from the owner, which has completed cleanup.
        usv_sample.start_sent_ms = 0;
        stop_usv_sampling("USV: sampling failed", type == SampleMessage::FailedLoiter);
        break;
    default:
        break;
    }
    return true;
}

void ModeAuto::cleanup_usv_sampling(bool cancel_active)
{
    rover.mode_loiter.set_sampling_phase(ModeLoiter::SamplingPhase::None);
    if (cancel_active && usv_sample.start_sent_ms != 0 && !nav_scripting.done) {
        send_usv_sampling(SampleMessage::Cancel);
    }
    usv_sample = {};
}

void ModeAuto::stop_usv_sampling(const char *reason, bool loiter)
{
    const Location sample_wp = usv_sample.waypoint;
    cleanup_usv_sampling(true);
    start_stop();
    if (loiter && rover.ekf_position_ok() && !rover.failsafe.ekf &&
        rover.set_mode(rover.mode_loiter, ModeReason::FAILSAFE)) {
        rover.mode_loiter.set_target(sample_wp);
        GCS_SEND_TEXT(MAV_SEVERITY_WARNING, "%s, LOITER", reason);
    } else {
        rover.set_mode(rover.mode_hold, ModeReason::FAILSAFE);
        GCS_SEND_TEXT(MAV_SEVERITY_CRITICAL, "%s, HOLD", reason);
    }
}

bool ModeAuto::verify_usv_sampling()
{
    if (_submode != SubMode::Sampling) {
        return false;
    }
    const uint32_t now = AP_HAL::millis();
    const uint32_t elapsed = now - nav_scripting.start_ms;
    if (!hal.util->get_soft_armed() || !rover.ekf_position_ok() || rover.failsafe.ekf) {
        stop_usv_sampling("USV: sampling lost navigation");
    } else if (!check_trigger()) {
        stop_usv_sampling("USV: sampling AUTO trigger off");
    } else if (elapsed > payload_timeout_ms &&
               (rover.usv_payload.last_update_ms == 0 ||
                now - rover.usv_payload.last_update_ms > payload_timeout_ms)) {
        stop_usv_sampling("USV: sampling lost companion");
    } else if (nav_scripting.done) {
        rover.mode_loiter.set_sampling_phase(ModeLoiter::SamplingPhase::None);
        return true;
    } else if (usv_sample.start_sent_ms != 0) {
        const float base_r = MAX(g2.loit_radius.get(), 0.0f);
        const float quiet_r = MAX(base_r * quiet_radius_mult, base_r + quiet_radius_offset_m);
        const float bailout_r = MAX(base_r * bailout_radius_mult, quiet_r + bailout_radius_margin_m);
        const float abort_r = MAX(base_r * abort_radius_mult, bailout_r + abort_radius_margin_m);
        if (usv_sample.owner_seen_ms == 0 && now - usv_sample.start_sent_ms > request_timeout_ms) {
            stop_usv_sampling("USV: sampling start unconfirmed");
        } else if (usv_sample.owner_seen_ms != 0 && now - usv_sample.owner_seen_ms > owner_timeout_ms) {
            stop_usv_sampling("USV: sampling owner link lost");
        } else if (rover.mode_loiter.use_usv_boat_loiter() &&
                   rover.current_loc.get_distance(usv_sample.waypoint) > abort_r) {
            stop_usv_sampling("USV: sampling drift exceeded limit", true);
        }
    } else if (elapsed > settle_timeout_ms && usv_sample.offer_sent_ms == 0) {
        stop_usv_sampling("USV: sampling waypoint did not settle");
    } else {
        Vector3f velocity;
        const bool stable = rover.current_loc.get_distance(usv_sample.waypoint) <= g2.loit_radius &&
                            ahrs.get_velocity_NED(velocity) && velocity.xy().length_squared() <= sq(0.15f) &&
                            fabsf(ahrs.get_gyro().z) <= 0.08f;
        if (!stable) {
            usv_sample.stable_since_ms = 0;
            usv_sample.reply_link = nullptr;
            if (elapsed > settle_timeout_ms) {
                stop_usv_sampling("USV: sampling waypoint did not settle");
            }
        } else if (usv_sample.stable_since_ms == 0) {
            usv_sample.stable_since_ms = now;
        } else if (now - usv_sample.stable_since_ms >= settle_ms) {
            if (now - usv_sample.stable_since_ms > settle_ms + request_timeout_ms) {
                stop_usv_sampling("USV: sampling bridge not ready");
            } else if (usv_sample.reply_link != nullptr) {
                if (send_usv_sampling(SampleMessage::Start)) {
                    usv_sample.start_sent_ms = now;
                    GCS_SEND_TEXT(MAV_SEVERITY_INFO, "USV: sampling id=%u", nav_scripting.id);
                }
            } else if (usv_sample.offer_sent_ms == 0 || now - usv_sample.offer_sent_ms >= 500) {
                usv_sample.offer_sent_ms = now;
                send_usv_sampling(SampleMessage::Offer);
            }
        }
    }
    return false;
}

#endif
