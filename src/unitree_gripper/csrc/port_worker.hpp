#pragma once

#include <atomic>
#include <chrono>
#include <cmath>
#include <condition_variable>
#include <cstdint>
#include <map>
#include <memory>
#include <mutex>
#include <stdexcept>
#include <string>
#include <thread>
#include <unistd.h>
#include <vector>

namespace unitree_gripper {

struct ExchangeReply {
    bool ok = false;
    int motor_id = -1;
    int mode = -1;
    float q = 0.0f;
    float dq = 0.0f;
    float tau = 0.0f;
    int merror = 0;
};

class IMotorTransport {
public:
    virtual ~IMotorTransport() = default;
    virtual float gear_ratio() const = 0;
    virtual int brake_mode() const = 0;
    virtual int foc_mode() const = 0;
    virtual ExchangeReply exchange(
        int motor_id,
        int mode,
        float rotor_q,
        float rotor_dq,
        float rotor_tau,
        float rotor_kp,
        float rotor_kd,
        int timeout) = 0;
    virtual void close() noexcept = 0;
};

struct ProbeResult {
    enum class Status {
        ABSENT,
        READY,
        FAULT,
    };
    Status status = Status::ABSENT;
    float output_q = 0.0f;
    float output_dq = 0.0f;
    float output_tau = 0.0f;
    double timestamp_s = 0.0;
    std::string error_reason;
};

struct MotorSnapshot {
    int motor_id = -1;
    bool feedback_valid = false;
    float position = 0.0f;
    float velocity = 0.0f;
    float torque = 0.0f;
    double timestamp_s = 0.0;
    int mode = -1;
    bool entered_foc = false;
    std::string fault_reason;
    std::string unconfirmed_brake_reason;
};

struct PortSnapshot {
    std::string port_name;
    std::string port_error;
    std::vector<MotorSnapshot> motors;
};

inline int64_t monotonic_now_ns() {
    return std::chrono::duration_cast<std::chrono::nanoseconds>(
        std::chrono::steady_clock::now().time_since_epoch()).count();
}

inline double ns_to_seconds(int64_t ns) {
    return static_cast<double>(ns) * 1e-9;
}

inline ProbeResult probe_motor_on_transport(
    IMotorTransport& transport,
    int motor_id,
    int wake_sleep_us = 2000) {
    const float g = transport.gear_ratio();
    if (!std::isfinite(g) || g <= 0.0f) {
        return {ProbeResult::Status::FAULT, 0.0f, 0.0f, 0.0f, 0.0,
                "SDK 返回了无效的 M4010 减速比"};
    }
    const int brake_mode = transport.brake_mode();
    const int foc_mode = transport.foc_mode();

    auto evaluate_brake = [&](const ExchangeReply& reply, bool final_try) -> ProbeResult {
        if (!reply.ok || reply.motor_id != motor_id) {
            return {ProbeResult::Status::ABSENT, 0.0f, 0.0f, 0.0f, 0.0, ""};
        }
        if (!std::isfinite(reply.q)) {
            return {ProbeResult::Status::FAULT, 0.0f, 0.0f, 0.0f, 0.0,
                    "探测返回非有限位置"};
        }
        if (reply.merror != 0) {
            return {ProbeResult::Status::FAULT, 0.0f, 0.0f, 0.0f, 0.0,
                    "电机故障码 " + std::to_string(reply.merror)};
        }
        if (reply.mode == brake_mode) {
            return {ProbeResult::Status::READY,
                    reply.q / g,
                    reply.dq / g,
                    reply.tau * g,
                    ns_to_seconds(monotonic_now_ns()),
                    ""};
        }
        if (final_try) {
            return {ProbeResult::Status::FAULT, 0.0f, 0.0f, 0.0f, 0.0,
                    "未确认制动模式: mode=" + std::to_string(reply.mode)};
        }
        return {ProbeResult::Status::ABSENT, 0.0f, 0.0f, 0.0f, 0.0, ""};
    };

    try {
        ExchangeReply reply = transport.exchange(
            motor_id, brake_mode, 0.0f, 0.0f, 0.0f, 0.0f, 0.0f, 1);
        ProbeResult result = evaluate_brake(reply, false);
        if (result.status != ProbeResult::Status::ABSENT) {
            return result;
        }
    } catch (const std::exception& exc) {
        return {ProbeResult::Status::FAULT, 0.0f, 0.0f, 0.0f, 0.0, exc.what()};
    }

    // 首次上电时部分电机对首帧制动无应答，使用一次零力矩、零增益 FOC 帧唤醒后再确认制动。
    try {
        (void)transport.exchange(
            motor_id, foc_mode, 0.0f, 0.0f, 0.0f, 0.0f, 0.0f, 0);
    } catch (const std::exception&) {
        // 唤醒帧失败后仍尝试制动确认。
    }

    for (int attempt = 0; attempt < 2; ++attempt) {
        if (wake_sleep_us > 0) {
            std::this_thread::sleep_for(std::chrono::microseconds(wake_sleep_us));
        }
        try {
            ExchangeReply reply = transport.exchange(
                motor_id, brake_mode, 0.0f, 0.0f, 0.0f, 0.0f, 0.0f, 1);
            ProbeResult result = evaluate_brake(reply, attempt == 1);
            if (result.status != ProbeResult::Status::ABSENT) {
                return result;
            }
        } catch (const std::exception& exc) {
            return {ProbeResult::Status::FAULT, 0.0f, 0.0f, 0.0f, 0.0, exc.what()};
        }
    }

    return {ProbeResult::Status::ABSENT, 0.0f, 0.0f, 0.0f, 0.0, ""};
}

class PortWorker {
public:
    PortWorker(
        std::string port_name,
        std::shared_ptr<IMotorTransport> transport,
        const std::vector<ProbeResult>& probed_motors,
        const std::vector<int>& motor_ids,
        float kp_out,
        float kd_out,
        double feedback_timeout_s,
        double period_s = 0.002,
        int max_brake_attempts = 3,
        int lock_fd = -1)
        : port_name_(std::move(port_name)),
          transport_(std::move(transport)),
          kp_out_(kp_out),
          kd_out_(kd_out),
          feedback_timeout_ns_(static_cast<int64_t>(feedback_timeout_s * 1e9)),
          period_ns_(static_cast<int64_t>(period_s * 1e9)),
          max_brake_attempts_(max_brake_attempts > 0 ? max_brake_attempts : 1),
          lock_fd_(lock_fd) {
        if (!transport_) {
            throw std::invalid_argument("transport 不能为空");
        }
        gear_ratio_ = transport_->gear_ratio();
        if (!std::isfinite(gear_ratio_) || gear_ratio_ <= 0.0f) {
            throw std::runtime_error("SDK 返回了无效的 M4010 减速比");
        }
        brake_mode_ = transport_->brake_mode();
        foc_mode_ = transport_->foc_mode();
        if (motor_ids.empty() || motor_ids.size() != probed_motors.size()) {
            throw std::invalid_argument("motor_ids 与 probed_motors 数量不匹配");
        }
        for (size_t i = 0; i < motor_ids.size(); ++i) {
            MotorSlot slot;
            slot.id = motor_ids[i];
            slot.feedback_valid = (probed_motors[i].status == ProbeResult::Status::READY);
            slot.position = probed_motors[i].output_q;
            slot.velocity = probed_motors[i].output_dq;
            slot.torque = probed_motors[i].output_tau;
            slot.feedback_ns = static_cast<int64_t>(probed_motors[i].timestamp_s * 1e9);
            slot.mode = brake_mode_;
            slots_.push_back(slot);
        }
    }

    ~PortWorker() {
        stop_no_gil_handling();
    }

    PortWorker(const PortWorker&) = delete;
    PortWorker& operator=(const PortWorker&) = delete;

    void start() {
        std::lock_guard<std::mutex> lock(state_mutex_);
        if (started_) {
            return;
        }
        started_ = true;
        stop_requested_ = false;
        worker_thread_ = std::thread(&PortWorker::run, this);
    }

    void set_target(int motor_id, float output_q) {
        if (!std::isfinite(output_q)) {
            return;
        }
        std::lock_guard<std::mutex> lock(state_mutex_);
        for (auto& slot : slots_) {
            if (slot.id == motor_id) {
                slot.target_output_q = output_q;
                slot.has_target = true;
                slot.target_updated_ns = monotonic_now_ns();
                break;
            }
        }
    }

    void clear_target(int motor_id) {
        std::lock_guard<std::mutex> lock(state_mutex_);
        for (auto& slot : slots_) {
            if (slot.id == motor_id) {
                slot.has_target = false;
                break;
            }
        }
    }

    PortSnapshot snapshot() const {
        std::lock_guard<std::mutex> lock(state_mutex_);
        PortSnapshot snap;
        snap.port_name = port_name_;
        snap.port_error = port_error_;
        snap.motors.reserve(slots_.size());
        for (const auto& slot : slots_) {
            MotorSnapshot m;
            m.motor_id = slot.id;
            m.feedback_valid = slot.feedback_valid;
            m.position = slot.position;
            m.velocity = slot.velocity;
            m.torque = slot.torque;
            m.timestamp_s = ns_to_seconds(slot.feedback_ns);
            m.mode = slot.mode;
            m.entered_foc = slot.entered_foc;
            m.fault_reason = slot.fault_reason;
            m.unconfirmed_brake_reason = slot.unconfirmed_brake_reason;
            snap.motors.push_back(std::move(m));
        }
        return snap;
    }

    bool is_running() const {
        std::lock_guard<std::mutex> lock(state_mutex_);
        return running_;
    }

    // 必须在未持有 Python GIL 时调用 join，防止模拟 transport 回调死锁。
    void request_stop() {
        {
            std::lock_guard<std::mutex> lock(state_mutex_);
            stop_requested_ = true;
        }
        cv_.notify_all();
    }

    void join_and_release() {
        if (worker_thread_.joinable()) {
            worker_thread_.join();
        }
        release_resources();
    }

private:
    enum class Phase {
        IDLE_BRAKED,
        FOC_HOLD,
        ACTIVE_FOC,
        NEEDS_REHANDSHAKE,
    };

    struct MotorSlot {
        int id = -1;
        Phase phase = Phase::IDLE_BRAKED;
        bool feedback_valid = false;
        float position = 0.0f;
        float velocity = 0.0f;
        float torque = 0.0f;
        int64_t feedback_ns = 0;
        int mode = -1;

        bool has_target = false;
        float target_output_q = 0.0f;
        int64_t target_updated_ns = 0;

        bool entered_foc = false;
        int foc_hold_attempts = 0;
        float hold_output_q = 0.0f;
        bool wakeup_sent = false;

        std::string fault_reason;
        std::string unconfirmed_brake_reason;
    };

    void stop_no_gil_handling() {
        request_stop();
        join_and_release();
    }

    void release_resources() {
        std::shared_ptr<IMotorTransport> transport;
        int fd = -1;
        {
            std::lock_guard<std::mutex> lock(state_mutex_);
            transport = std::move(transport_);
            fd = lock_fd_;
            lock_fd_ = -1;
        }
        if (transport) {
            transport->close();
            transport.reset();
        }
        if (fd >= 0) {
            ::close(fd);
        }
    }

    static std::string describe_abnormal_reply(
        const ExchangeReply& reply, int expected_id, int expected_mode) {
        if (!reply.ok) {
            return "串口收发超时或未收到完整应答";
        }
        if (reply.motor_id != expected_id) {
            return "电机反馈 ID 不匹配: 期望 " + std::to_string(expected_id) +
                   ", 收到 " + std::to_string(reply.motor_id);
        }
        if (!std::isfinite(reply.q)) {
            return "电机返回非有限位置";
        }
        if (reply.merror != 0) {
            return "电机报告故障码 " + std::to_string(reply.merror);
        }
        if (reply.mode != expected_mode) {
            return "电机处于异常模式: 期望 " + std::to_string(expected_mode) +
                   ", 收到 " + std::to_string(reply.mode);
        }
        return "";
    }

    bool brake_slot(size_t index, std::string& failure_reason) {
        int motor_id = 0;
        {
            std::lock_guard<std::mutex> lock(state_mutex_);
            motor_id = slots_[index].id;
        }
        failure_reason.clear();
        for (int attempt = 0; attempt < max_brake_attempts_; ++attempt) {
            try {
                ExchangeReply reply = transport_->exchange(
                    motor_id, brake_mode_, 0.0f, 0.0f, 0.0f, 0.0f, 0.0f, 1);
                std::string err = describe_abnormal_reply(reply, motor_id, brake_mode_);
                if (err.empty()) {
                    std::lock_guard<std::mutex> lock(state_mutex_);
                    slots_[index].position = reply.q / gear_ratio_;
                    slots_[index].velocity = reply.dq / gear_ratio_;
                    slots_[index].torque = reply.tau * gear_ratio_;
                    slots_[index].feedback_ns = monotonic_now_ns();
                    slots_[index].mode = reply.mode;
                    slots_[index].entered_foc = false;
                    slots_[index].unconfirmed_brake_reason.clear();
                    return true;
                }
                failure_reason = err;
            } catch (const std::exception& exc) {
                failure_reason = exc.what();
            }
            if (attempt + 1 < max_brake_attempts_) {
                std::this_thread::sleep_for(
                    std::chrono::nanoseconds(period_ns_ > 0 ? period_ns_ : 2000000));
            }
        }
        std::lock_guard<std::mutex> lock(state_mutex_);
        slots_[index].entered_foc = false;
        slots_[index].unconfirmed_brake_reason =
            failure_reason.empty() ? "制动未确认" : failure_reason;
        return false;
    }

    void run() {
        {
            std::lock_guard<std::mutex> lock(state_mutex_);
            running_ = true;
        }
        const float gear_sq = gear_ratio_ * gear_ratio_;
        const float rotor_kp = kp_out_ / gear_sq;
        const float rotor_kd = kd_out_ / gear_sq;

        while (true) {
            const auto cycle_start = std::chrono::steady_clock::now();
            bool should_stop = false;
            size_t slot_count = 0;
            {
                std::lock_guard<std::mutex> lock(state_mutex_);
                should_stop = stop_requested_;
                slot_count = slots_.size();
            }
            if (should_stop) {
                break;
            }

            bool fatal_port_error = false;
            for (size_t i = 0; i < slot_count; ++i) {
                Phase phase;
                int motor_id = -1;
                bool has_target = false;
                float target_q = 0.0f;
                float hold_q = 0.0f;
                int hold_attempts = 0;
                bool wakeup_sent = false;
                bool target_stale = false;
                {
                    std::lock_guard<std::mutex> lock(state_mutex_);
                    if (stop_requested_) {
                        should_stop = true;
                        break;
                    }
                    auto& slot = slots_[i];
                    motor_id = slot.id;
                    if ((slot.phase == Phase::FOC_HOLD || slot.phase == Phase::ACTIVE_FOC) &&
                        slot.has_target &&
                        (monotonic_now_ns() - slot.target_updated_ns) > feedback_timeout_ns_) {
                        slot.has_target = false;
                        target_stale = true;
                    }
                    phase = slot.phase;
                    has_target = slot.has_target;
                    target_q = slot.target_output_q;
                    hold_q = slot.hold_output_q;
                    hold_attempts = slot.foc_hold_attempts;
                    wakeup_sent = slot.wakeup_sent;
                }

                if (should_stop) {
                    break;
                }

                if (target_stale) {
                    std::string brake_err;
                    bool braked = brake_slot(i, brake_err);
                    std::lock_guard<std::mutex> lock(state_mutex_);
                    slots_[i].fault_reason = "控制目标刷新超时";
                    slots_[i].phase = braked ? Phase::IDLE_BRAKED : Phase::NEEDS_REHANDSHAKE;
                    if (!braked) {
                        slots_[i].feedback_valid = false;
                    }
                    continue;
                }

                if (phase == Phase::IDLE_BRAKED) {
                    if (has_target) {
                        std::lock_guard<std::mutex> lock(state_mutex_);
                        auto& slot = slots_[i];
                        slot.phase = Phase::FOC_HOLD;
                        slot.foc_hold_attempts = 0;
                        slot.hold_output_q = slot.position;
                        phase = Phase::FOC_HOLD;
                        hold_q = slot.hold_output_q;
                        hold_attempts = 0;
                    } else {
                        try {
                            ExchangeReply reply = transport_->exchange(
                                motor_id, brake_mode_, 0.0f, 0.0f, 0.0f, 0.0f, 0.0f, 1);
                            if (reply.ok) {
                                std::string err = describe_abnormal_reply(
                                    reply, motor_id, brake_mode_);
                                std::lock_guard<std::mutex> lock(state_mutex_);
                                if (err.empty()) {
                                    slots_[i].feedback_valid = true;
                                    slots_[i].position = reply.q / gear_ratio_;
                                    slots_[i].velocity = reply.dq / gear_ratio_;
                                    slots_[i].torque = reply.tau * gear_ratio_;
                                    slots_[i].feedback_ns = monotonic_now_ns();
                                    slots_[i].mode = reply.mode;
                                    slots_[i].fault_reason.clear();
                                } else {
                                    slots_[i].feedback_valid = false;
                                    slots_[i].fault_reason = err;
                                }
                            }
                        } catch (const std::exception& exc) {
                            std::lock_guard<std::mutex> lock(state_mutex_);
                            slots_[i].feedback_valid = false;
                            slots_[i].fault_reason = exc.what();
                            port_error_ = exc.what();
                            fatal_port_error = true;
                            break;
                        }
                        continue;
                    }
                }

                if (phase == Phase::FOC_HOLD) {
                    {
                        std::lock_guard<std::mutex> lock(state_mutex_);
                        slots_[i].entered_foc = true;
                    }
                    try {
                        ExchangeReply reply = transport_->exchange(
                            motor_id, foc_mode_, hold_q * gear_ratio_,
                            0.0f, 0.0f, rotor_kp, rotor_kd, 0);
                        bool valid_base = reply.ok && reply.motor_id == motor_id &&
                                          std::isfinite(reply.q) && reply.merror == 0;
                        if (valid_base && reply.mode == foc_mode_) {
                            std::lock_guard<std::mutex> lock(state_mutex_);
                            auto& slot = slots_[i];
                            slot.feedback_valid = true;
                            slot.position = reply.q / gear_ratio_;
                            slot.velocity = reply.dq / gear_ratio_;
                            slot.torque = reply.tau * gear_ratio_;
                            slot.feedback_ns = monotonic_now_ns();
                            slot.mode = reply.mode;
                            slot.fault_reason.clear();
                            slot.phase = Phase::ACTIVE_FOC;
                        } else if (valid_base && reply.mode == brake_mode_ && hold_attempts + 1 < 3) {
                            std::lock_guard<std::mutex> lock(state_mutex_);
                            auto& slot = slots_[i];
                            slot.hold_output_q = reply.q / gear_ratio_;
                            slot.foc_hold_attempts = hold_attempts + 1;
                        } else {
                            std::string err = describe_abnormal_reply(
                                reply, motor_id, foc_mode_);
                            {
                                std::lock_guard<std::mutex> lock(state_mutex_);
                                slots_[i].feedback_valid = false;
                                slots_[i].has_target = false;
                                slots_[i].fault_reason =
                                    err.empty() ? "电机未进入位置控制模式" : err;
                            }
                            std::string brake_err;
                            (void)brake_slot(i, brake_err);
                            std::lock_guard<std::mutex> lock(state_mutex_);
                            slots_[i].phase = Phase::NEEDS_REHANDSHAKE;
                            slots_[i].wakeup_sent = false;
                        }
                    } catch (const std::exception& exc) {
                        {
                            std::lock_guard<std::mutex> lock(state_mutex_);
                            slots_[i].feedback_valid = false;
                            slots_[i].has_target = false;
                            slots_[i].fault_reason = exc.what();
                            port_error_ = exc.what();
                        }
                        fatal_port_error = true;
                        break;
                    }
                    continue;
                }

                if (phase == Phase::ACTIVE_FOC) {
                    if (!has_target) {
                        std::string brake_err;
                        bool braked = brake_slot(i, brake_err);
                        std::lock_guard<std::mutex> lock(state_mutex_);
                        slots_[i].phase = braked ? Phase::IDLE_BRAKED : Phase::NEEDS_REHANDSHAKE;
                        if (!braked) {
                            slots_[i].feedback_valid = false;
                            slots_[i].fault_reason = brake_err;
                        }
                        continue;
                    }
                    try {
                        ExchangeReply reply = transport_->exchange(
                            motor_id, foc_mode_, target_q * gear_ratio_,
                            0.0f, 0.0f, rotor_kp, rotor_kd, 0);
                        std::string err = describe_abnormal_reply(reply, motor_id, foc_mode_);
                        if (err.empty()) {
                            std::lock_guard<std::mutex> lock(state_mutex_);
                            auto& slot = slots_[i];
                            slot.feedback_valid = true;
                            slot.position = reply.q / gear_ratio_;
                            slot.velocity = reply.dq / gear_ratio_;
                            slot.torque = reply.tau * gear_ratio_;
                            slot.feedback_ns = monotonic_now_ns();
                            slot.mode = reply.mode;
                            slot.fault_reason.clear();
                        } else {
                            {
                                std::lock_guard<std::mutex> lock(state_mutex_);
                                slots_[i].feedback_valid = false;
                                slots_[i].has_target = false;
                                slots_[i].fault_reason = err;
                            }
                            std::string brake_err;
                            (void)brake_slot(i, brake_err);
                            std::lock_guard<std::mutex> lock(state_mutex_);
                            slots_[i].phase = Phase::NEEDS_REHANDSHAKE;
                            slots_[i].wakeup_sent = false;
                        }
                    } catch (const std::exception& exc) {
                        {
                            std::lock_guard<std::mutex> lock(state_mutex_);
                            slots_[i].feedback_valid = false;
                            slots_[i].has_target = false;
                            slots_[i].fault_reason = exc.what();
                            port_error_ = exc.what();
                        }
                        fatal_port_error = true;
                        break;
                    }
                    continue;
                }

                if (phase == Phase::NEEDS_REHANDSHAKE) {
                    try {
                        ExchangeReply reply = transport_->exchange(
                            motor_id, brake_mode_, 0.0f, 0.0f, 0.0f, 0.0f, 0.0f, 1);
                        std::string err = describe_abnormal_reply(reply, motor_id, brake_mode_);
                        if (err.empty()) {
                            std::lock_guard<std::mutex> lock(state_mutex_);
                            auto& slot = slots_[i];
                            slot.feedback_valid = true;
                            slot.position = reply.q / gear_ratio_;
                            slot.velocity = reply.dq / gear_ratio_;
                            slot.torque = reply.tau * gear_ratio_;
                            slot.feedback_ns = monotonic_now_ns();
                            slot.mode = reply.mode;
                            slot.entered_foc = false;
                            slot.has_target = false;
                            slot.wakeup_sent = false;
                            slot.fault_reason.clear();
                            slot.unconfirmed_brake_reason.clear();
                            slot.phase = Phase::IDLE_BRAKED;
                        } else if (!reply.ok && !wakeup_sent) {
                            {
                                std::lock_guard<std::mutex> lock(state_mutex_);
                                slots_[i].wakeup_sent = true;
                            }
                            try {
                                (void)transport_->exchange(
                                    motor_id, foc_mode_, 0.0f, 0.0f, 0.0f, 0.0f, 0.0f, 0);
                            } catch (const std::exception&) {
                            }
                        } else if (reply.ok) {
                            std::lock_guard<std::mutex> lock(state_mutex_);
                            slots_[i].feedback_valid = false;
                            slots_[i].fault_reason = err;
                        }
                    } catch (const std::exception& exc) {
                        std::lock_guard<std::mutex> lock(state_mutex_);
                        slots_[i].feedback_valid = false;
                        slots_[i].fault_reason = exc.what();
                        port_error_ = exc.what();
                        fatal_port_error = true;
                        break;
                    }
                }
            }

            if (fatal_port_error) {
                break;
            }

            std::unique_lock<std::mutex> lock(state_mutex_);
            if (stop_requested_) {
                break;
            }
            const auto next_tick = cycle_start + std::chrono::nanoseconds(
                period_ns_ > 0 ? period_ns_ : 2000000);
            cv_.wait_until(lock, next_tick, [this]() { return stop_requested_; });
            if (stop_requested_) {
                break;
            }
        }

        // 退出时对曾进入位置控制的电机执行有限次制动，并释放端口资源。
        size_t slot_count = 0;
        {
            std::lock_guard<std::mutex> lock(state_mutex_);
            slot_count = slots_.size();
        }
        for (size_t i = 0; i < slot_count; ++i) {
            bool need_brake = false;
            {
                std::lock_guard<std::mutex> lock(state_mutex_);
                need_brake = slots_[i].entered_foc;
            }
            if (need_brake) {
                std::string reason;
                (void)brake_slot(i, reason);
            }
        }

        {
            std::lock_guard<std::mutex> lock(state_mutex_);
            running_ = false;
        }
        release_resources();
    }

    std::string port_name_;
    std::shared_ptr<IMotorTransport> transport_;
    float gear_ratio_ = 1.0f;
    int brake_mode_ = 0;
    int foc_mode_ = 1;
    float kp_out_ = 5.0f;
    float kd_out_ = 0.05f;
    int64_t feedback_timeout_ns_ = 500000000;
    int64_t period_ns_ = 2000000;
    int max_brake_attempts_ = 3;
    int lock_fd_ = -1;

    mutable std::mutex state_mutex_;
    std::condition_variable cv_;
    std::vector<MotorSlot> slots_;
    std::string port_error_;
    bool started_ = false;
    bool running_ = false;
    bool stop_requested_ = false;
    std::thread worker_thread_;
};

}  // namespace unitree_gripper
